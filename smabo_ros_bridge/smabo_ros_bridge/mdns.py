"""Publish this PC as smabo-ros.local (mDNS), so a browser can reach this PC (rosbridge, the screen)
without typing the PC's address. The pure parts are here; mdns_node runs them.

On Linux with network_mode: host the container shares the PC's network, so the
name is published from inside the container. Docker Desktop (Mac / Windows)
runs containers in a VM whose multicast never reaches the LAN (tested: the
answer only reaches the Mac over the VM bridge), so there the PC publishes the
name itself: tools/announce_mdns.sh (macOS, dns-sd).
"""

import ipaddress
import socket
from urllib.parse import urlparse

SERVICE_TYPE = "_smabo-ros._tcp.local."


def is_docker_desktop(kernel_release: str) -> bool:
    """Docker Desktop's VM kernel says linuxkit (e.g. 6.10.14-linuxkit)."""
    return "linuxkit" in kernel_release


def server_host(server_url: str) -> str:
    """ws://192.168.1.20:9090 -> 192.168.1.20 ('' when not set)."""
    return urlparse(server_url).hostname or "" if server_url else ""


def usable_ip(ip: str) -> bool:
    """A LAN address other devices can reach (not loopback / link-local)."""
    try:
        a = ipaddress.ip_address(ip)
    except ValueError:
        return False
    return a.version == 4 and not (a.is_loopback or a.is_link_local or a.is_unspecified)


def route_ip(target: str) -> str:
    """The local address used to reach target (UDP connect sends nothing)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect((target, 9))
        return s.getsockname()[0]
    except OSError:
        return ""
    finally:
        s.close()


def pick_ip(server_url: str, route=route_ip) -> str:
    """Our LAN address: the one facing the phone, else the default route."""
    for target in (server_host(server_url), "192.0.2.1"):   # 192.0.2.1: TEST-NET, never answered
        if not target:
            continue
        try:
            target = socket.gethostbyname(target)
        except OSError:
            continue
        ip = route(target)
        if usable_ip(ip):
            return ip
    return ""


def service_info(name: str, ip: str, port: int):
    """name.local -> ip, and a _smabo-ros._tcp service on port (rosbridge)."""
    from zeroconf import ServiceInfo
    return ServiceInfo(SERVICE_TYPE, f"{name}.{SERVICE_TYPE}", port=port,
                       addresses=[socket.inet_aton(ip)], server=f"{name}.local.")
