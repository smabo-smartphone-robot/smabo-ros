"""ui_server serves the built screen over HTTP."""

import threading
import urllib.request

import pytest

rclpy = pytest.importorskip("rclpy")  # ui_server imports rclpy at the top

from smabo_ros.ui_server import make_server  # noqa: E402


def test_serves_the_built_files(tmp_path):
    (tmp_path / "index.html").write_text("<title>smabo-ros</title>")
    server = make_server(str(tmp_path), 0, "127.0.0.1")
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        url = f"http://127.0.0.1:{server.server_address[1]}/"
        with urllib.request.urlopen(url, timeout=5) as r:
            assert r.status == 200
            assert r.headers["Cache-Control"] == "no-cache"
            assert b"smabo-ros" in r.read()
    finally:
        server.shutdown()
