"""Starting a node: spin it until Ctrl-C, then destroy it and shut ROS down.

Every node's ``main`` is one line, ``run(TheNode, args)``, so they all start and
stop the same way.
"""

from __future__ import annotations

from typing import Any, Callable

import rclpy
from rclpy.executors import MultiThreadedExecutor


def run(node_class, args=None, threads: int | None = None,
        before_destroy: Callable[[Any], None] | None = None) -> None:
    """Create ``node_class()`` and spin it.

    threads: None spins on this thread; a number (0: as many as the executor picks)
    uses a MultiThreadedExecutor, for nodes whose callbacks wait on other callbacks.
    before_destroy: called with the node before it is destroyed (to stop what it started).
    """
    rclpy.init(args=args)
    node = node_class()
    try:
        if threads is None:
            rclpy.spin(node)
        else:
            executor = MultiThreadedExecutor(num_threads=threads or None)
            executor.add_node(node)
            executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if before_destroy is not None:
            before_destroy(node)
        node.destroy_node()
        rclpy.try_shutdown()
