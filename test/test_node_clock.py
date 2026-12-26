"""Test which clock estop_node's timers run on. Needs ROS; skipped without it."""

import time

import pytest

rclpy = pytest.importorskip('rclpy')

from rclpy.context import Context  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402

from estop.estop_node import EstopNode  # noqa: E402

DOMAIN = 93     # never 0, the real robots'
NO_BOX = ['--ros-args', '-p', 'serial_port:=/dev/no_box', '-p', 'raw_dds_enabled:=false']


def _messages(sim, still_clock):
    """
    Return how many /estop/triggered messages a node without a box publishes in 1 s.

    still_clock: the node's ROS clock stands still, as the wall clock's timers see it until a clock that was set back
    has caught up.
    """
    context = Context()
    rclpy.init(args=NO_BOX + ['-p', f'use_sim_time:={str(sim).lower()}'], context=context, domain_id=DOMAIN)
    try:
        rclpy_node = _node_in(context)
        if still_clock:
            clock = rclpy_node.get_clock()
            clock._set_ros_time_is_active(True)
            clock.set_ros_time_override(Time(seconds=1000, clock_type=clock.clock_type))
        listener = rclpy.create_node('listener', context=context)
        heard = []
        listener.create_subscription(Bool, '/estop/triggered', heard.append, 10)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(rclpy_node)
        executor.add_node(listener)
        end = time.monotonic() + 2.0
        while time.monotonic() < end - 1.0:
            executor.spin_once(timeout_sec=0.01)
        heard.clear()
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
        rclpy_node.close()
        return len(heard)
    finally:
        rclpy.shutdown(context=context)


def _node_in(context):
    """Return an EstopNode of the context; the node itself takes none."""
    init, made = rclpy.node.Node.__init__, None
    try:
        rclpy.node.Node.__init__ = lambda self, name, **how: init(self, name, context=context, **how)
        made = EstopNode()
    finally:
        rclpy.node.Node.__init__ = init
    return made


def test_a_clock_that_was_set_back_does_not_stop_the_button():
    """SAFETY: on a real robot the node goes on publishing at its rate while the wall clock waits."""
    assert _messages(sim=False, still_clock=True) > 50


def test_a_sims_node_waits_for_the_sims_clock():
    """SAFETY: with use_sim_time and no /clock, as on a real robot's domain, the node is silent."""
    assert _messages(sim=True, still_clock=False) == 0
