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
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from ros2_amr_nmpc_telemetry.timed_benchmark import (
    NS, SCHEMA, read_report, reference_record, valid_ns)

from ros2_amr_nmpc_telemetry.timed_capture_protocol import (
    CaptureCancellation, capture_protocol, cleanup, MARGIN_NS, DURATIONS)

TOPICS = ("/clock", "/ground_truth", "/odometry/filtered", "/controller/telemetry_json")


def stamp_ns(stamp):
    if stamp.sec < 0 or not 0 <= stamp.nanosec < NS:
        return None
    return int(stamp.sec) * NS + int(stamp.nanosec)


def coordinate(value):
    return float(value) if math.isfinite(value) else None


class Capture(Node):
    def __init__(self, file):
        super().__init__("timed_gazebo_capture")
        self.file = file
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

    def write(self, record):
        self.file.write(json.dumps(record, allow_nan=False, separators=(",", ":")) + "\n")
        self.records += 1

    def on_clock(self, msg):
        ns = stamp_ns(msg.clock)
        if valid_ns(ns):
            self.latest_clock_ns = ns
        self.write({"kind": "clock", "stamp_ns": ns})

    def on_pose(self, kind, msg):
        p = msg.pose.pose.position
        self.write({"kind": kind, "stamp_ns": stamp_ns(msg.header.stamp),
                    "frame_id": msg.header.frame_id, "child_frame_id": msg.child_frame_id,
                    "x": coordinate(p.x), "y": coordinate(p.y)})

    def on_reference(self, msg):
        sample = reference_record(msg.data)
        if (sample["kind"] == "reference" and valid_ns(sample["stamp_ns"])
                and self.first_ref_ns is None):
            self.first_ref_ns = sample["stamp_ns"]
            self.first_ref_elapsed_sec = sample["elapsed_sec"]
        self.write(sample)


def capture(out, revision, duration_seconds=10, cancellation=None):
    window_ns, max_wall_seconds, min_pairs = capture_protocol(duration_seconds)
    cancellation = cancellation or CaptureCancellation()
    out.mkdir()  # A new directory is mandatory; never overwrite evidence.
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
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    with raw_path.open("x") as raw, (out / "launch.log").open("x") as log:
        try:
            probe = Capture(raw)
            quiet_until = time.monotonic() + 0.75
            while time.monotonic() < quiet_until:
                cancellation.check()
                rclpy.spin_once(probe, timeout_sec=0.05)
            if any(probe.count_publishers(topic) for topic in TOPICS) or probe.records:
                raise RuntimeError("existing publishers in dedicated domain; refused to launch")
            cancellation.check()
            process = subprocess.Popen([
                "ros2", "launch", "ros2_amr_nmpc_telemetry", "amr_gazebo.launch.py",
                "gui:=false", "rviz:=false"],
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + max_wall_seconds
            while time.monotonic() < deadline:
                cancellation.check()
                rclpy.spin_once(probe, timeout_sec=0.02)
                if process.poll() is not None:
                    raise RuntimeError("Gazebo launch exited before measurement completed")
                if (probe.first_ref_ns is not None and probe.latest_clock_ns >=
                        probe.first_ref_ns + window_ns + MARGIN_NS):
                    # Trailing clock margin permits the final query bracket.
                    # Do not choose the window based on RMSE or coverage.
                    publisher_counts = {topic: probe.count_publishers(topic) for topic in TOPICS}
                    if not all(count == 1 for count in publisher_counts.values()):
                        raise RuntimeError("expected one publisher for each source")
                    break
            else:
                raise RuntimeError("wall deadline expired before fixed sim-time window completed")
        except (Exception, KeyboardInterrupt) as exc:
            reason = str(exc) or type(exc).__name__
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
    if cancellation.requested:
        reason = reason or f"capture cancelled by signal {cancellation.requested}"
    # Missing first reference leaves an explicit incomplete manifest, not a metric.
    start = first_ref if first_ref is not None else 1
    manifest = {
        "schema": SCHEMA, "source_revision": revision,
        "simulation": "amr_gazebo.launch.py (C++ controller, headless, nominal, one capture)",
        "capture_status": "complete" if reason is None and cleanup_ok else "incomplete",
        "capture_failure": reason, "owned_process_cleanup": cleanup_ok,
        "publisher_counts": publisher_counts,
        "window_start_ns": start, "window_end_ns": start + window_ns,
        "window_policy": f"first captured positive active C++ telemetry tick; score {duration_seconds} sim seconds",
        "duration_seconds": duration_seconds, "max_wall_seconds": max_wall_seconds,
        "seed_policy": "simulator seed not explicitly controlled; repeated nominal initializations, not independent seeds",
        "first_reference_elapsed_sec": first_elapsed, "last_seen_clock_ns": latest_clock,
        "max_truth_gap_ns": 80_000_000, "max_query_gap_ns": 250_000_000,
        "min_pairs": min_pairs, "min_coverage": 0.90, "origin_tolerance_m": 0.10,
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
    parser.add_argument("--duration-seconds", type=int, choices=DURATIONS, default=10)
    args = parser.parse_args()
    if not re.fullmatch("[0-9a-f]{40}", args.revision):
        parser.error("provide a full source commit SHA")
    if not (os.environ.get("ROS_DOMAIN_ID") and os.environ.get("ROS_LOCALHOST_ONLY") == "1"
            and os.environ.get("GZ_PARTITION")):
        parser.error("dedicated ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY=1 and GZ_PARTITION required")
    cancellation = CaptureCancellation()
    previous = {sig: signal.signal(sig, cancellation.request)
                for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        return capture(args.output, args.revision, args.duration_seconds, cancellation)
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
