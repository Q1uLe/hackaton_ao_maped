"""Clean start/stop for the go1_nav rclpy nodes.

rclpy's default SIGINT handler shuts the context down while the executor may be inside
take_message(), which then raises RuntimeError / ExternalShutdownException and prints a
traceback (seen in Gazebo with `scan_filter`). Here rclpy installs no signal handler; our
handler only sets a flag, the executor loop ends, `on_exit` runs while the context is still
valid (so e.g. cmd_vel_gate can still publish a zero command), then the node is destroyed
and rclpy shut down.
"""

import signal
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def run(node_factory, args=None, on_exit=None, period=0.1):
    """Create the node with node_factory(), spin until SIGINT/SIGTERM, then clean up.

    Returns the node's exit code attribute `exit_code` if it has one, else 0."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stop = threading.Event()

    def handler(signum, frame):
        stop.set()

    previous = {s: signal.signal(s, handler) for s in (signal.SIGINT, signal.SIGTERM)}
    node = None
    try:
        node = node_factory()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        while not stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=period)
        if on_exit is not None:
            on_exit(node)
        return getattr(node, 'exit_code', 0)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for s, h in previous.items():
            signal.signal(s, h)
