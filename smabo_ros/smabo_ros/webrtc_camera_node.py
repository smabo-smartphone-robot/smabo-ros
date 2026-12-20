"""WebRTC camera ingestion node: terminate smabo-app's WebRTC video in ROS.

Why this exists: rosbridge is a JSON-over-WebSocket bridge, so pushing camera
frames through it as ``sensor_msgs/CompressedImage`` (base64 JSON) is slow and
jittery. Instead this node is a **WebRTC peer** (reusing ``webrtc_hub``)
that receives the phone's video directly (P2P, hardware codec), pulls frames and
republishes them as a **native ``sensor_msgs/Image``** (``/camera/image_raw``)
on the DDS bus, each with its ``sensor_msgs/CameraInfo`` (``/camera/camera_info``). Vision / Nav2 consume that with native ROS transport — fast.

Only the small WebRTC **signaling** (SDP / ICE) rides rosbridge, as small
messages (SessionDescription, IceCandidate, CameraPreview):

    app → /webrtc/offer        node → /webrtc/answer
    app → /webrtc/ice_candidate      (node's ICE is bundled in the answer SDP)
    web → /webrtc/preview      node → /webrtc/preview/offer
    web → /webrtc/preview/answer
    web → /webrtc/preview/ice_candidate

The hub is asyncio-based while rclpy is not, so an asyncio loop runs on a
background thread; ROS subscription callbacks schedule the hub coroutines onto
it with ``run_coroutine_threadsafe``. rclpy publishers are thread-safe, so the
frame / signaling publishes happen straight from the asyncio thread.

Each image is stamped with when the phone captured it, not when it was decoded
here: the frame's RTP timestamp (the sender's capture clock) is mapped onto ROS
time with smabo_ros_bridge's ClockSync (the offset seen on the fastest recent
frame). Arrival alone jitters by up to a second when the host is busy. What
remains is a constant lag (the fastest encode + network + decode).

aiortc is imported lazily by ``webrtc_hub``; without it the node logs a
warning and idles (the rest of the graph still runs).
"""

import array
import asyncio
import copy
import json
import os
import threading

import numpy as np
import rclpy
from rclpy.node import Node

from camera_info_manager import CameraInfoManager
from sensor_msgs.msg import CameraInfo, Image
from smabo_interfaces.msg import CameraPreview, IceCandidate, SessionDescription
from std_msgs.msg import String

from smabo_ros.msgs import message, values
from smabo_ros.webrtc_hub import WebRtcHub, prefer_ice_networks

from smabo_ros_bridge.clock_sync import ClockSync

# rosbridge has no per-client addressing: /webrtc/preview/offer reaches every open
# smabo-web. So each web client names itself with a "peer" id in its preview /
# answer / ICE messages, the node keeps one hub peer per id, and stamps the id into
# the offer so only that client answers. Clients without an id share this key.
_WEB_PEER = "web"


def camera_info(calibration: CameraInfo, image: Image) -> CameraInfo:
    """The CameraInfo of [image]. A calibration of another picture size does not fit it:
    then, and without one, K is zero (= not calibrated)."""
    fits = (calibration.width, calibration.height) == (image.width, image.height)
    info = copy.copy(calibration) if fits else CameraInfo(width=image.width, height=image.height)
    info.header = image.header
    return info


class WebRtcCameraNode(Node):
    def __init__(self) -> None:
        super().__init__("webrtc_camera")

        self.declare_parameter("frame_id", "camera_optical_frame")
        self.declare_parameter("image_topic", "camera/image_raw")
        self.declare_parameter("info_topic", "camera/camera_info")
        # the calibration file; made by camera_calibration through /camera/set_camera_info
        self.declare_parameter("camera_info_url", "")
        self.declare_parameter("config_topic", "vision/config")
        self.declare_parameter("capture_fps", 30.0)
        # Comma-separated CIDRs whose host ICE candidates are tried first (see
        # webrtc_hub.prefer_ice_networks); docker-compose sets it for
        # Docker Desktop. Empty = aioice's default (no preference).
        self.declare_parameter("ice_prefer_networks", os.environ.get("SMABO_ICE_PREFER", ""))

        self._frame_id = self.get_parameter("frame_id").value
        # sender capture clock (RTP) -> ROS time (a new peer's random RTP clock is a jump: start over)
        self._clock_sync = ClockSync()
        prefer_ice_networks(str(self.get_parameter("ice_prefer_networks").value).split(","))

        self._img_pub = self.create_publisher(
            Image, self.get_parameter("image_topic").value, 10)
        self._info_pub = self.create_publisher(
            CameraInfo, self.get_parameter("info_topic").value, 10)
        self._info = CameraInfoManager(self, "phone", self.get_parameter("camera_info_url").value, "/camera")
        self._info.loadCameraInfo()
        # Signaling publishers (node → app / web), created up-front.
        self._answer_pub = self.create_publisher(SessionDescription, "webrtc/answer", 10)
        self._offer_pub = self.create_publisher(SessionDescription, "webrtc/preview/offer", 10)

        # asyncio loop on a background thread (aiortc lives here).
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()

        self._hub = WebRtcHub(
            process_frame=self._publish_frame,
            send_app=self._send_app,
            send_web=self._send_web,
        )
        self._hub.set_fps(float(self.get_parameter("capture_fps").value))

        # Signaling subscriptions (app / web → node).
        for msg_type, topic, take in (
                (SessionDescription, "webrtc/offer", self._on_offer),
                (IceCandidate, "webrtc/ice_candidate", self._on_app_ice),
                (CameraPreview, "webrtc/preview", self._on_preview),
                (SessionDescription, "webrtc/preview/answer", self._on_web_answer),
                (IceCandidate, "webrtc/preview/ice_candidate", self._on_web_ice)):
            self.create_subscription(msg_type, topic, take, 10)
        self.create_subscription(
            String, self.get_parameter("config_topic").value, self._on_config, 10)

        if not self._hub.available:
            self.get_logger().warning(
                "aiortc が無いため WebRTC カメラ取り込みは無効です。"
                "python3-aiortc を入れてください（rosdep install）。")
        self.get_logger().info("smabo-ros webrtc_camera node started")

    # --------------------------------------------------------------- asyncio
    def _run_loop(self) -> None:
        asyncio.set_event_loop(self._loop)
        self._loop.run_forever()

    def _submit(self, coro) -> None:
        asyncio.run_coroutine_threadsafe(coro, self._loop)

    # ----------------------------------------------------- hub callbacks
    async def _publish_frame(self, bgr) -> None:
        """Hub hands us a BGR ndarray → publish it as sensor_msgs/Image.

        Building and publishing a ~1 MB Image runs on a worker thread so the
        asyncio loop (ICE / DTLS / RTP for every peer) never stalls on it.
        """
        if bgr is None or bgr.ndim != 3:
            return
        stamp = None
        if self._hub.frame_time is not None:
            stamp = self._clock_sync.to_host(*self._hub.frame_time)
        await asyncio.get_running_loop().run_in_executor(None, self._publish_image, bgr, stamp)

    def _publish_image(self, bgr, stamp: float | None = None) -> None:
        h, w = bgr.shape[:2]
        msg = Image()
        if stamp is None:
            msg.header.stamp = self.get_clock().now().to_msg()
        else:
            msg.header.stamp.sec = int(stamp)
            msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
        msg.header.frame_id = self._frame_id
        msg.height = int(h)
        msg.width = int(w)
        msg.encoding = "bgr8"
        msg.is_bigendian = 0
        msg.step = int(w * 3)
        # array('B') takes rclpy's fast path; assigning bytes makes the generated
        # setter type-check all ~1M elements in Python (~1-2 s per frame).
        data = array.array("B")
        data.frombytes(np.ascontiguousarray(bgr).tobytes())
        msg.data = data
        self._img_pub.publish(msg)
        self._info_pub.publish(camera_info(self._info.getCameraInfo(), msg))

    async def _send_app(self, answer: dict) -> None:
        self._answer_pub.publish(message(SessionDescription, answer))

    async def _send_web(self, peer: str, offer: dict) -> None:
        # peer: the addressee, only this client answers
        self._offer_pub.publish(message(SessionDescription, {**offer, "peer": peer}))

    # ------------------------------------------------------------ ROS subs
    def _on_offer(self, msg: SessionDescription) -> None:
        self._submit(self._hub.handle_app_offer(values(msg)))

    def _on_app_ice(self, msg: IceCandidate) -> None:
        self._submit(self._hub.add_app_ice(values(msg)))

    def _on_preview(self, msg: CameraPreview) -> None:
        do = self._hub.start_web_preview if msg.enabled else self._hub.stop_web_preview
        self._submit(do(msg.peer or _WEB_PEER))

    def _on_web_answer(self, msg: SessionDescription) -> None:
        self._submit(self._hub.handle_web_answer(msg.peer or _WEB_PEER, values(msg)))

    def _on_web_ice(self, msg: IceCandidate) -> None:
        self._submit(self._hub.add_web_ice(msg.peer or _WEB_PEER, values(msg)))

    def _on_config(self, msg: String) -> None:
        try:
            patch = json.loads(msg.data)
        except Exception:
            return
        if isinstance(patch, dict) and "capture_fps" in patch:
            self._hub.set_fps(patch["capture_fps"])

    # --------------------------------------------------------------- teardown
    def destroy_node(self) -> bool:
        try:
            self._submit(self._hub.close_app())
        except Exception:
            pass
        self._loop.call_soon_threadsafe(self._loop.stop)
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WebRtcCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
