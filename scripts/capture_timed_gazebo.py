#!/usr/bin/env python3
"""Bounded, read-only capture of the C++ Gazebo simulation in an isolated domain.

This script starts ONLY amr_gazebo.launch.py in headless mode. It never
publishes ROS messages or calls motion services. The unchanged simulator
controller publishes to the isolated simulated robot; never run with hardware.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from ros2_amr_nmpc_telemetry.timed_benchmark import (
    NS, SCHEMA, read_report, reference_record, valid_ns)

from ros2_amr_nmpc_telemetry.startup_observation import SparseStartupTrace

WINDOW_NS = 10 * NS
MARGIN_NS = 200_000_000
MAX_WALL_SECONDS = 90
TOPICS = ("/clock", "/ground_truth", "/odometry/filtered", "/controller/telemetry_json")


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS:
        return None
    return int(stamp.sec) * NS + int(stamp.nanosec)


def coordinate(value):
    return float(value) if math.isfinite(value) else None


class Capture(Node):
    def __init__(self, file, startup_trace=None):
        super().__init__("timed_gazebo_capture")
        self.file = file
        self.startup_trace = startup_trace
        self.first_ref_ns = None
        self.first_ref_elapsed_sec = None
        self.latest_clock_ns = 0
        self.records = 0
        best_effort = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT)
        clock_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=64, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Clock, TOPICS[0], self.on_clock, clock_qos)
        self.create_subscription(Odometry, TOPICS[1], lambda msg: self.on_pose("truth", msg), best_effort)
        self.create_subscription(Odometry, TOPICS[2], lambda msg: self.on_pose("estimate", msg), reliable)
        self.create_subscription(String, TOPICS[3], self.on_reference, reliable)
        if startup_trace is not None:
            startup_trace.observe("startup", "observer_subscriptions_created")
            for topic in ("/cmd_vel", "/gazebo/cmd_vel"):
                self.create_subscription(Twist, topic, lambda msg, t=topic: self.on_command(t, msg), best_effort)

    def on_command(self, topic, msg):
        # Twist carries no source stamp. Observe only receipt/order, not source time.
        values = (msg.linear.x, msg.angular.z)
        reason = ("invalid" if not all(math.isfinite(v) for v in values)
                  else "nonzero" if any(values) else "zero")
        self.startup_trace.observe(topic, reason,
                                   observer_latest_clock_ns=self.latest_clock_ns)

    def observe_graph(self):
        if self.startup_trace is None:
            return
        for topic in (*TOPICS, "/cmd_vel", "/gazebo/cmd_vel"):
            count = self.count_publishers(topic)
            self.startup_trace.observe("graph:" + topic, str(count),
                                       publisher_count=count,
                                       observer_latest_clock_ns=self.latest_clock_ns)

    def write(self, record):
        self.file.write(json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n")
        self.records += 1

    def on_clock(self, msg):
        ns = stamp_ns(msg.clock)
        if self.startup_trace is not None:
            prior = self.latest_clock_ns
            self.startup_trace.observe("clock_first", "first_received", source_ns=ns)
            if valid_ns(ns):
                if not prior:
                    self.startup_trace.observe("clock_positive", "first_positive", source_ns=ns)
                elif ns > prior:
                    self.startup_trace.observe("clock_progress", "first_progress", source_ns=ns)
        if valid_ns(ns):
            self.latest_clock_ns = ns
        self.write({"kind": "clock", "stamp_ns": ns})

    def on_pose(self, kind, msg):
        p = msg.pose.pose.position
        if self.startup_trace is not None:
            self.startup_trace.observe(kind, "first_received", source_ns=stamp_ns(msg.header.stamp),
                                       observer_latest_clock_ns=self.latest_clock_ns)
        self.write({"kind": kind, "stamp_ns": stamp_ns(msg.header.stamp),
                    "frame_id": msg.header.frame_id, "child_frame_id": msg.child_frame_id,
                    "x": coordinate(p.x), "y": coordinate(p.y)})

    def on_reference(self, msg):
        sample = reference_record(msg.data)
        if self.startup_trace is not None:
            self.startup_trace.observe("controller_telemetry", sample["kind"],
                                       source_ns=sample.get("stamp_ns"),
                                       observer_latest_clock_ns=self.latest_clock_ns)
        if (sample["kind"] == "reference" and valid_ns(sample["stamp_ns"])
                and self.first_ref_ns is None):
            self.first_ref_ns = sample["stamp_ns"]
            self.first_ref_elapsed_sec = sample["elapsed_sec"]
        self.write(sample)


def group_alive(pid):
    try:
        os.killpg(pid, 0)
        return True
    except ProcessLookupError:
        return False


def cleanup(process):
    """Terminate only the process group created by this capture."""
    if process is None:
        return True
    for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        if not group_alive(process.pid):
            process.poll()
            return True
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + wait
        while time.monotonic() < deadline:
            process.poll()  # Reap the launch parent before checking its group.
            if not group_alive(process.pid):
                return True
            time.sleep(0.1)
    process.poll()
    return not group_alive(process.pid)


def capture(out, revision, startup_diagnostics=False):
    out.mkdir()  # A new directory is mandatory; never overwrite evidence.
    startup_trace = SparseStartupTrace(out / "observer-startup.json") if startup_diagnostics else None
    diagnostic_env = dict(os.environ)
    if startup_diagnostics:
        diagnostic_env["AMR_STARTUP_DIAGNOSTICS_DIR"] = str(out.resolve())
    else:
        diagnostic_env.pop("AMR_STARTUP_DIAGNOSTICS_DIR", None)
    raw_path = out / "records.jsonl"
    manifest_path = out / "manifest.json"
    process = None
    probe = None
    reason = None
    publisher_counts = {}
    first_ref = None
    first_elapsed = None
    latest_clock = 0
    cleanup_ok = False
    rclpy.init(args=[])
    with raw_path.open("x") as raw, (out / "launch.log").open("x") as log:
        try:
            probe = Capture(raw, startup_trace)
            next_graph = time.monotonic()
            quiet_until = time.monotonic() + 0.75
            while time.monotonic() < quiet_until:
                rclpy.spin_once(probe, timeout_sec=0.05)
                if startup_diagnostics and time.monotonic() >= next_graph:
                    probe.observe_graph()
                    next_graph = time.monotonic() + 0.2
            if any(probe.count_publishers(topic) for topic in TOPICS) or probe.records:
                raise RuntimeError("existing publishers in dedicated domain; refused to launch")
            process = subprocess.Popen([
                "ros2", "launch", "ros2_amr_nmpc_telemetry", "amr_gazebo.launch.py",
                "gui:=false", "rviz:=false"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=diagnostic_env)
            if startup_trace is not None:
                startup_trace.observe("launch", "owned_launch_started")
            deadline = time.monotonic() + MAX_WALL_SECONDS
            while time.monotonic() < deadline:
                rclpy.spin_once(probe, timeout_sec=0.02)
                if startup_diagnostics and time.monotonic() >= next_graph:
                    probe.observe_graph()
                    next_graph = time.monotonic() + 0.2
                if process.poll() is not None:
                    raise RuntimeError("Gazebo launch exited before measurement completed")
                if (probe.first_ref_ns is not None and probe.latest_clock_ns >=
                        probe.first_ref_ns + WINDOW_NS + MARGIN_NS):
                    # Trailing clock margin permits the final query bracket.
                    # Do not choose the window based on RMSE or coverage.
                    publisher_counts = {topic: probe.count_publishers(topic) for topic in TOPICS}
                    if not all(count == 1 for count in publisher_counts.values()):
                        raise RuntimeError("expected one publisher for each source")
                    break
            else:
                raise RuntimeError("wall deadline expired before fixed sim-time window completed")
        except (Exception, KeyboardInterrupt) as exc:
            reason = str(exc)
        finally:
            try:
                if probe is not None:
                    first_ref = probe.first_ref_ns
                    first_elapsed = probe.first_ref_elapsed_sec
                    latest_clock = probe.latest_clock_ns
                    probe.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception as exc:
                reason = reason or f"recorder shutdown failed: {exc}"
            finally:
                cleanup_ok = cleanup(process)
    if startup_trace is not None:
        startup_trace.observe("cleanup", "owned_cleanup_complete" if cleanup_ok else "owned_cleanup_failed")
        startup_trace.save()
    # Missing first reference leaves an explicit incomplete manifest, not a metric.
    start = first_ref if first_ref is not None else 1
    manifest = {
        "schema": SCHEMA, "source_revision": revision,
        "simulation": "amr_gazebo.launch.py (C++ controller, headless, nominal, one capture)",
        "capture_status": "complete" if reason is None and cleanup_ok else "incomplete",
        "capture_failure": reason, "owned_process_cleanup": cleanup_ok,
        "publisher_counts": publisher_counts,
        "window_start_ns": start, "window_end_ns": start + WINDOW_NS,
        "window_policy": "first captured positive active C++ telemetry tick; score 10 sim seconds",
        "first_reference_elapsed_sec": first_elapsed, "last_seen_clock_ns": latest_clock,
        "max_truth_gap_ns": 80_000_000, "max_query_gap_ns": 250_000_000,
        "min_pairs": 100, "min_coverage": 0.90, "origin_tolerance_m": 0.10,
        "truth_pose_contract": "Gazebo OdometryPublisher odom/base_link, planar spawn x=y=yaw=0",
        "estimate_pose_contract": "EKF message publication stamp, odom/base_link; not sensor acquisition time",
        "reference_contract": "actual controller JSON x_ref/y_ref and stamp_sec, 6-decimal seconds; "
                              "frame inferred from source contract, not an explicit message frame",
    }
    with manifest_path.open("x") as m:
        json.dump(manifest, m, indent=2, allow_nan=False)
        m.write("\n")
    report = read_report(raw_path, manifest_path)
    with (out / "report.json").open("x") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(report, indent=2), flush=True)
    return 0 if report["passed"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--revision", required=True, help="checked-out Git commit SHA")
    parser.add_argument("--simulation-only", action="store_true", required=True)
    parser.add_argument("--startup-diagnostics", action="store_true",
                        help="bounded observation-only traces; simulation only")
    args = parser.parse_args()
    if not re.fullmatch("[0-9a-f]{40}", args.revision):
        parser.error("provide a full source commit SHA")
    if not (os.environ.get("ROS_DOMAIN_ID") and os.environ.get("ROS_LOCALHOST_ONLY") == "1"
            and os.environ.get("GZ_PARTITION")):
        parser.error("dedicated ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY=1 and GZ_PARTITION required")
    return capture(args.output, args.revision, args.startup_diagnostics)


if __name__ == "__main__":
    raise SystemExit(main())
