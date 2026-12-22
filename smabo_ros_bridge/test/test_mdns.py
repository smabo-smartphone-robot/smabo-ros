from smabo_ros_bridge import mdns


def test_docker_desktop_kernel():
    assert mdns.is_docker_desktop("6.10.14-linuxkit")
    assert not mdns.is_docker_desktop("6.8.0-45-generic")


def test_server_host():
    assert mdns.server_host("ws://192.168.1.20:9090/") == "192.168.1.20"
    assert mdns.server_host("ws://smabo-app.local:9090/") == "smabo-app.local"
    assert mdns.server_host("") == ""


def test_usable_ip():
    assert mdns.usable_ip("192.168.11.7")
    for bad in ("127.0.0.1", "169.254.1.2", "0.0.0.0", "nope", "::1"):
        assert not mdns.usable_ip(bad)


def test_pick_ip_prefers_the_route_to_the_phone():
    seen = []
    def route(target):
        seen.append(target)
        return "192.168.11.7" if target == "192.168.1.20" else "10.0.0.5"
    assert mdns.pick_ip("ws://192.168.1.20:9090/", route) == "192.168.11.7"
    assert seen == ["192.168.1.20"]


def test_pick_ip_falls_back_to_the_default_route():
    assert mdns.pick_ip("", lambda t: "10.0.0.5") == "10.0.0.5"
    assert mdns.pick_ip("ws://192.168.1.20:9090/", lambda t: "127.0.0.1") == ""
