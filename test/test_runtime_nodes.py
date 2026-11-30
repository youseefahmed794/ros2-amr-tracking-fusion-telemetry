"""Exercise real ROS messages and controller validation, without Gazebo installed."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import pytest
import rclpy
import json
import numpy as np
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rclpy.node import Node

from ros2_amr_nmpc_telemetry import adaptive_controller_node as controller
from ros2_amr_nmpc_telemetry import ekf_localization_node as ekf_module
from ros2_amr_nmpc_telemetry import simulator_node as sim_module


def test_python_controller_rejects_and_normalizes_quaternion(monkeypatch):
    monkeypatch.setattr(controller, 'WEBSOCKETS_AVAILABLE', False)
    rclpy.init()
    node = controller.AdaptiveAMRControllerNode()
    try:
        msg = Odometry()
        msg.pose.pose.orientation.w = 0.0
        msg.header.stamp = node.get_clock().now().to_msg()
        node.odom_callback(msg)
        assert node.last_state_time is None
        assert node.state_gate.last is None
        msg.pose.pose.orientation.z = 2*math.sin(0.7)
        msg.pose.pose.orientation.w = 2*math.cos(0.7)
        node.odom_callback(msg)
        assert node.yaw == pytest.approx(1.4)
        accepted = node.last_state_time
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x = math.nan
        node.odom_callback(msg)
        assert node.last_state_time == accepted
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_gazebo_command_gate_loss_stop_and_recovery(tmp_path):
    """Separate watchdog process, frozen ROS time, real DDS, no Gazebo claims."""
    script = Path(__file__).resolve().parents[1]/'scripts/command_watchdog_node.py'
    with (tmp_path/'watchdog.log').open('w') as log:
        process = subprocess.Popen([sys.executable, str(script), '--ros-args',
                                    '-p', 'use_sim_time:=true'],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        rclpy.init()
        probe = Node('command_gate_test_probe')
        publisher = probe.create_publisher(Twist, '/cmd_vel', 1)
        records = []
        probe.create_subscription(Twist, '/gazebo/cmd_vel',
                                  lambda msg: records.append((time.monotonic(), msg)), 10)

        def spin(seconds, command=None):
            end = time.monotonic()+seconds
            while time.monotonic() < end:
                assert process.poll() is None, (tmp_path/'watchdog.log').read_text()
                if command is not None:
                    publisher.publish(command)
                rclpy.spin_once(probe, timeout_sec=0.005)
                time.sleep(0.005)

        try:
            # Allow bounded DDS discovery before measuring command-loss timing.
            startup_deadline = time.monotonic() + 15.0
            while time.monotonic() < startup_deadline:
                if records and publisher.get_subscription_count() > 0:
                    break
                spin(0.05)
            assert publisher.get_subscription_count() > 0, 'Watchdog command subscription not discovered'
            assert records and records[-1][1].linear.x == 0, 'Missing startup zeros'
            moving = Twist(); moving.linear.x = 0.6; moving.angular.z = 0.2
            spin(0.3, moving)
            assert records[-1][1].linear.x == pytest.approx(0.6)
            stopped_publishing = time.monotonic()
            records.clear()
            spin(0.4)
            zero = [(t, m) for t, m in records if m.linear.x == m.angular.z == 0]
            assert zero, 'Command loss did not produce zero'
            assert zero[0][0]-stopped_publishing < 0.3
            assert records[-1][1].linear.x == records[-1][1].angular.z == 0
            spin(0.25, moving)
            assert records[-1][1].linear.x == pytest.approx(0.6), 'No recovery'
            invalid = Twist(); invalid.linear.x = math.nan
            spin(0.1, invalid)
            assert records[-1][1].linear.x == records[-1][1].angular.z == 0
            assert all(math.isfinite(m.linear.x) and math.isfinite(m.angular.z) for _, m in records)
        finally:
            probe.destroy_node()
            rclpy.shutdown()
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                process.wait(timeout=5)


def test_ekf_localization_node_message_in_message_out():
    """Verify EKFLocalizationNode sensor ingestion, state prediction and filtered output."""
    if not rclpy.ok():
        rclpy.init()
    node = ekf_module.EKFLocalizationNode()
    captured_filtered = []
    captured_bias = []

    node.filtered_pub.publish = lambda msg: captured_filtered.append(msg)
    node.bias_pub.publish = lambda msg: captured_bias.append(msg)

    try:
        # 1. Without fresh sensor data, predict_and_publish skips publishing
        node.predict_and_publish()
        assert len(captured_filtered) == 0

        # 2. Feed valid wheel odometry message
        now_msg = node.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = now_msg
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.twist.twist.linear.x = 0.5
        odom.twist.twist.angular.z = 0.05
        node.odom_callback(odom)
        assert node.last_odom is not None

        # 3. Feed valid IMU data message
        imu = Imu()
        imu.header.stamp = now_msg
        imu.header.frame_id = 'base_link'
        imu.angular_velocity.z = 0.055  # true rate + nominal bias
        node.imu_callback(imu)
        assert node.last_imu is not None

        # 4. Predict and publish filtered state
        time.sleep(0.02)
        node.predict_and_publish()
        assert len(captured_filtered) >= 1
        filtered = captured_filtered[-1]
        assert filtered.header.frame_id == 'odom'
        assert filtered.child_frame_id == 'base_link'
        assert math.isfinite(filtered.pose.pose.position.x)
        assert math.isfinite(filtered.twist.twist.linear.x)

        # 5. Check bias status publication
        node.publish_bias_status()
        assert len(captured_bias) >= 1
        bias_info = json.loads(captured_bias[-1].data)
        assert 'bias_rad_s' in bias_info
        assert bias_info['both_sensors_fresh'] is True

        # 6. Test rejection of non-finite (NaN) sensor inputs
        bad_odom = Odometry()
        bad_odom.header.stamp = node.get_clock().now().to_msg()
        bad_odom.twist.twist.linear.x = float('nan')
        state_before = node.filter.x.copy()
        node.odom_callback(bad_odom)
        assert np.allclose(node.filter.x, state_before)

        bad_imu = Imu()
        bad_imu.header.stamp = node.get_clock().now().to_msg()
        bad_imu.angular_velocity.z = float('nan')
        node.imu_callback(bad_imu)
        assert np.allclose(node.filter.x, state_before)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_simulator_node_message_in_message_out():
    """Verify SimulatorNode command handling, physics integration and sensor publication."""
    if not rclpy.ok():
        rclpy.init()
    node = sim_module.SimulatorNode()
    captured_truth = []
    captured_odom = []
    captured_imu = []

    node.truth_pub.publish = lambda msg: captured_truth.append(msg)
    node.odom_pub.publish = lambda msg: captured_odom.append(msg)
    node.imu_pub.publish = lambda msg: captured_imu.append(msg)

    try:
        # 1. Command ingestion
        cmd = Twist()
        cmd.linear.x = 1.0
        cmd.angular.z = 0.5
        node.on_command(cmd)
        assert math.isclose(node.plant.target[0] + node.plant.target[1],
                            (2.0 * cmd.linear.x) / node.plant.config.wheel_radius, rel_tol=1e-4)

        # 2. Step physics and verify output publication
        for _ in range(6):
            time.sleep(0.015)
            node.step()

        assert len(captured_truth) >= 1
        assert len(captured_odom) >= 1
        assert len(captured_imu) >= 1

        truth = captured_truth[-1]
        assert truth.header.frame_id == 'odom'
        assert math.isfinite(truth.pose.pose.position.x)
        assert math.isfinite(truth.twist.twist.linear.x)

        odom = captured_odom[-1]
        assert math.isfinite(odom.twist.twist.linear.x)
        assert math.isfinite(odom.twist.twist.angular.z)

        imu = captured_imu[-1]
        assert math.isfinite(imu.angular_velocity.z)

        # 3. Test command dropout fault window rejection
        node.scenario = 'command_dropout'
        node.start = time.monotonic() - 13.0  # within fault window 12 <= t < 16
        cmd_dropout = Twist()
        cmd_dropout.linear.x = 2.5
        prev_target = node.plant.target.copy()
        node.on_command(cmd_dropout)
        assert np.allclose(node.plant.target, prev_target)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
