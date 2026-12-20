"""Which web pages may talk to this PC (origin.py)."""

import pytest

from smabo_ros_bridge.origin import origin_allowed


@pytest.mark.parametrize("host, origin", [
    ("192.168.1.5:9091", None), (None, None), ("smabo-ros.local:9091", "http://smabo-ros.local:9091"),
    ("192.168.1.5:9090", "http://192.168.1.5:9091"), ("localhost:9090", "http://localhost:5173"),
    ("[::1]:9090", "http://[::1]:9091")])
def test_let_in(host, origin):
    assert origin_allowed(host, origin)


@pytest.mark.parametrize("host, origin", [
    ("192.168.1.5:9091", "http://evil.example"), ("192.168.1.5:9091", "null"), ("192.168.1.5:9091", ""),
    ("192.168.1.5:9091", "http://8.8.8.8"), ("192.168.1.5:9091", "http://10.0.0.1.evil.example"),
    ("evil.example:9091", "http://evil.example:9091"), ("evil.example:9091", None)])   # DNS rebinding
def test_refused(host, origin):
    assert not origin_allowed(host, origin)
