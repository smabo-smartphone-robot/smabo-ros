"""Serve smabo-ros's own control screen (Navigation / Motion Plan, built from web/).

A plain HTTP server for the built files (docker/Dockerfile builds web/ into
/opt/smabo_ui). Open http://<this PC's address>:<port>/ in a browser; the page
then talks to this PC's rosbridge.

Parameters:
  port  (9091)            the port to serve on (all addresses)
  root  (/opt/smabo_ui)   the built files (web/dist)
"""

import functools
import os
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node


class _Handler(SimpleHTTPRequestHandler):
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
