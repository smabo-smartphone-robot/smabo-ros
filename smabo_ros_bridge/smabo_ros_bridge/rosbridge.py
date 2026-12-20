"""rosbridge_websocket, refusing web pages of other sites (origin.py).

rosbridge_server's own check lets every page in, so a page open in a browser on this
network could drive the robot. Its parameters are unchanged.
"""

import os
import runpy

from ament_index_python.packages import get_package_prefix
from rosbridge_server import RosbridgeWebSocket

from .origin import origin_allowed


def check_origin(self, origin: str) -> bool:
    return origin_allowed(self.request.headers.get("Host"), origin)


def main() -> None:
    RosbridgeWebSocket.check_origin = check_origin
    runpy.run_path(os.path.join(get_package_prefix("rosbridge_server"), "lib", "rosbridge_server",
                                "rosbridge_websocket"), run_name="__main__")
