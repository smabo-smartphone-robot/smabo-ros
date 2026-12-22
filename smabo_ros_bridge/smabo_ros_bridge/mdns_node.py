"""mdns: publish this PC as <name>.local (default smabo-ros.local), so this PC can be reached by name (optional).

Parameters:
  name      host name to publish (default smabo-ros -> smabo-ros.local)
  port      rosbridge's port (default 9090)
  ip        the address to publish (default: picked; see mdns.pick_ip)
  server_url   used to pick the address that faces the phone
"""

import platform

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from . import mdns


class MdnsNode(Node):
    def __init__(self) -> None:
        super().__init__("mdns")
        name = self.declare_parameter("name", "smabo-ros").value
        port = int(self.declare_parameter("port", 9090).value)
        ip = self.declare_parameter("ip", "").value
        server_url = self.declare_parameter("server_url", "").value
        self._zc = self._info = None
        if not ip and mdns.is_docker_desktop(platform.release()):
            self.get_logger().warn(
                f"Docker Desktop: {name}.local cannot be published from the container. "
                "Run tools/announce_mdns.sh on the PC (macOS), or open the screen by the PC's address (http://<address>:9091/).")
            return
        ip = ip or mdns.pick_ip(server_url)
        if not ip:
            self.get_logger().warn(f"no LAN address found; {name}.local is not published")
            return
        try:
            from zeroconf import Zeroconf
        except ImportError:
            self.get_logger().warn("python zeroconf is not installed (docker compose build); "
                                   f"{name}.local is not published")
            return
        self._zc = Zeroconf()
        self._info = mdns.service_info(name, ip, port)
        try:
            self._zc.register_service(self._info)
        except Exception as e:   # NonUniqueNameException: someone else has the name
            self.get_logger().error(f"could not publish {name}.local: {e}")
            self._zc.close()
            self._zc = self._info = None
            return
        self.get_logger().info(f"published {name}.local -> {ip} (rosbridge :{port})")

    def close(self) -> None:
        if self._zc:
            self._zc.unregister_service(self._info)
            self._zc.close()


def main() -> None:
    rclpy.init()
    node = MdnsNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
