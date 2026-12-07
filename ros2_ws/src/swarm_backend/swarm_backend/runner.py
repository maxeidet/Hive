"""Helpers for writing flight sequences as plain top-to-bottom code.

The ROS executor spins in a background thread (so setpoint streams and state updates
keep running) while the main thread issues commands and waits on drone state.
"""
import threading
import time
from collections.abc import Callable
from contextlib import contextmanager

from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

# PX4 only disarms once its land detector is sure, which takes a while after touchdown,
# and much longer in wall-clock time when Gazebo runs slower than real time.
LAND_TIMEOUT_S = 180.0
SPIN_STEP_S = 0.1  # the background spin checks this often whether to stop


@contextmanager
def spinning(node: Node):
    """Spin `node` in a background thread for the duration of the with-block.

    The thread spins in short steps and is stopped and joined before the executor shuts
    down: shutting it down under a running executor.spin() destroys handles that spin is
    still using (rclpy: "InvalidHandle: cannot use Destroyable because destruction was
    requested", a traceback at the end of every scenario that stopped on an error)."""
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    stop = threading.Event()

    def spin() -> None:
        while not stop.is_set():
            try:
                executor.spin_once(timeout_sec=SPIN_STEP_S)
            except Exception:  # noqa: BLE001 - the context is going away: just stop
                if stop.is_set() or not executor.context.ok():
                    return
                raise

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()
    try:
        yield executor
    finally:
        stop.set()
        thread.join(timeout=2.0)
        executor.shutdown()


def wait_until(predicate: Callable[[], bool], timeout: float, what: str,
               poll_period: float = 0.1) -> None:
    """Block until predicate() is true, or raise TimeoutError naming `what`."""
    deadline = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() > deadline:
            raise TimeoutError(f'Timed out after {timeout:.0f} s waiting for {what}')
        time.sleep(poll_period)
