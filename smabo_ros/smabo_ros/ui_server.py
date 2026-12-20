"""Serve smabo-ros's own control screen (Navigation / Motion Plan, built from web/).

A plain HTTP server for the built files (docker/Dockerfile builds web/ into
/opt/smabo_ui). Open http://<this PC's address>:<port>/ in a browser; the page
then talks to this PC's rosbridge.

It also takes the robot packages uploaded from the Motion Plan and Navigation tabs
(robot_package: a zip with every file the stack needs), kept in ~/smabo-robot
(robot_config.user_dir):

  GET    /api/robots                    the uploaded packages
  POST   /api/robots/<name>?kind=plan   a zip (plan | nav) → what was found, what is missing
         (&connection=driver: an arm with its own ROS 2 driver)
                                        and what does not fit; saved when complete
  DELETE /api/robots/<name>

Parameters:
  port  (9091)            the port to serve on (all addresses)
  root  (/opt/smabo_ui)   the built files (web/dist)
"""

import functools
import json
import os
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import rclpy
from rclpy.node import Node

from smabo_ros import robot_config, robot_package
from smabo_ros.robot_config import ConfigError
from smabo_ros_bridge.origin import origin_allowed


def reserved_names() -> set[str]:
    """Names a package cannot take: smabo's own robot models."""
    try:
        return {os.path.splitext(n)[0] for n in os.listdir(robot_config.robots_dir())}
    except Exception:   # noqa: BLE001  (no ROS install: nothing shipped to clash with)
        return set()


class RobotApi:
    """/api/robots: what the handler calls (JSON out; PackageError → 400)."""

    def __init__(self, user: str | None = None) -> None:
        self.user = user or robot_config.user_dir()

    def list(self) -> dict:
        return {"packages": robot_package.list_packages(self.user)}

    def upload(self, name: str, kind: str, body: bytes, connection: str = "servo") -> dict:
        result = robot_package.upload(self.user, name, kind, body, reserved_names(), connection)
        result["name"] = name
        result["source"] = robot_package.model_path(self.user, name) if result["saved"] else ""
        return result

    def delete(self, name: str) -> dict:
        robot_package.delete(self.user, name)
        return {"deleted": name}


MAX_BODY = robot_package.MAX_BYTES


class _Handler(SimpleHTTPRequestHandler):
    api: RobotApi | None = None

    def _send_json(self, code: int, obj: object) -> None:
        data = json.dumps(obj, ensure_ascii=False).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def _api(self, method: str) -> bool:
        """Handle /api/robots…; False when the path is not the API's."""
        url = urlsplit(self.path)
        parts = [p for p in url.path.split("/") if p]
        if parts[:2] != ["api", "robots"]:
            return False
        if not origin_allowed(self.headers.get("Host"), self.headers.get("Origin")):
            self._send_json(403, {"error": "forbidden"})   # a page of another site
            return True
        try:
            body = b""
            if method == "POST":
                n = int(self.headers.get("Content-Length") or 0)
                if n > MAX_BODY:
                    raise robot_package.PackageError("the zip is too big (64 MB at most)")
                body = self.rfile.read(n)
            api = self.api or RobotApi()
            rest = parts[2:]
            if method == "GET" and not rest:
                out = api.list()
            elif method == "POST" and len(rest) == 1:
                query = parse_qs(url.query)
                out = api.upload(rest[0], query.get("kind", [""])[0], body,
                                 query.get("connection", ["servo"])[0])
            elif method == "DELETE" and len(rest) == 1:
                out = api.delete(rest[0])
            else:
                self._send_json(404, {"error": "no such API"})
                return True
            self._send_json(200, out)
        except (robot_package.PackageError, ConfigError, ValueError) as e:
            self._send_json(400, {"error": str(e)})
        except Exception as e:   # noqa: BLE001  (an answer, not a dropped connection)
            self._send_json(500, {"error": f"{type(e).__name__}: {e}"})
        return True

    def do_GET(self) -> None:
        if not self._api("GET"):
            super().do_GET()

    def do_POST(self) -> None:
        if not self._api("POST"):
            self.send_error(405)

    def do_DELETE(self) -> None:
        if not self._api("DELETE"):
            self.send_error(405)

    def end_headers(self) -> None:
        # a rebuilt image must not be hidden behind a cached index.html
        if self.path in ("/", "/index.html"):
            self.send_header("Cache-Control", "no-cache")
        super().end_headers()

    def log_message(self, fmt: str, *args) -> None:  # quiet: no line per request
        pass


def make_server(root: str, port: int, host: str = "") -> ThreadingHTTPServer:
    """An HTTP server for the files under root (not started)."""
    handler = functools.partial(_Handler, directory=root)
    server = ThreadingHTTPServer((host, port), handler)
    server.daemon_threads = True
    return server


class UiServer(Node):
    def __init__(self) -> None:
        super().__init__("ui_server")
        self.declare_parameter("port", 9091)
        self.declare_parameter("root", "/opt/smabo_ui")
        port = int(self.get_parameter("port").value)
        root = str(self.get_parameter("root").value)
        if not os.path.isfile(os.path.join(root, "index.html")):
            self.get_logger().error(f"no screen in {root} (build web/: npm run build, or rebuild the image)")
        self._server = make_server(root, port)
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(f"smabo-ros control screen on http://<this PC>:{port}/ ({root})")

    def destroy_node(self) -> bool:
        self._server.shutdown()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = UiServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
