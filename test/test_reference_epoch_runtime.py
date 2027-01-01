"""Exercise the real Python controller callbacks on an isolated fake clock."""
import pytest
import rclpy
from rclpy.time import Time
from nav_msgs.msg import Odometry

from ros2_amr_nmpc_telemetry import adaptive_controller_node as module


def test_python_epoch_active_stop_recovery_with_existing_dt_bounds(monkeypatch):
    monkeypatch.setattr(module, "WEBSOCKETS_AVAILABLE", False)
    rclpy.init()
    node = module.AdaptiveAMRControllerNode()
    captured = []
    node.cmd_pub.publish = lambda msg: captured.append(msg)
    base = node.last_control_time.nanoseconds
    clock_type = node.last_control_time.clock_type

    class Clock:
        offset = 0
        def now(self):
            return Time(nanoseconds=base+self.offset, clock_type=clock_type)

    clock = Clock()
    monkeypatch.setattr(node, "get_clock", lambda: clock)

    def state(offset):
        msg = Odometry()
        msg.header.stamp = Time(nanoseconds=base+offset, clock_type=clock_type).to_msg()
        msg.pose.pose.orientation.w = 1.0
        node.odom_callback(msg)
        assert node.last_state_time.nanoseconds == base+offset

    def tick(offset, stopped, elapsed=None, stamp=None):
        clock.offset = offset
        if stamp is not None:
            state(stamp)
        node.control_loop_callback()
        cmd = captured[-1]
        if stopped:
            assert node.latest_telemetry["status"] == "stopped"
            assert cmd.linear.x == cmd.angular.z == 0
        else:
            assert node.latest_telemetry["timestamp_sec"] == pytest.approx(elapsed)
            assert abs(cmd.linear.x) <= node.v_max and abs(cmd.angular.z) <= node.omega_max

    try:
        tick(1_000_000_000, True)
        assert node.reference_epoch.origin_ns is None
        tick(1_000_000_000, True, stamp=1_000_000_000)  # fresh, dt=0
        assert node.reference_epoch.origin_ns is None
        tick(1_040_000_000, False, 0.0, stamp=1_040_000_000)
        epoch = node.reference_epoch.origin_ns
        assert epoch == base+1_040_000_000
        tick(1_040_000_000, True)
        # Python's existing dt bound is 200 ms, unlike C++'s 100 ms.
        tick(1_279_000_000, True)
        tick(1_319_000_000, False, 0.279, stamp=1_319_000_000)
        tick(1_359_000_000, True, stamp=1_360_000_000)
        tick(1_399_000_000, False, 0.359, stamp=1_399_000_000)
        tick(1_039_000_000, True)
        tick(1_440_000_000, True, stamp=1_440_000_000)
        tick(1_480_000_000, False, 0.440, stamp=1_480_000_000)
        assert node.reference_epoch.origin_ns == epoch
    finally:
        node.destroy_node()
        rclpy.shutdown()
