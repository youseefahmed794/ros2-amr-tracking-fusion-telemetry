#!/usr/bin/env python3
"""One predeclared staged civilian Gazebo simulation; never publish commands."""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import rclpy
from rclpy.signals import SignalHandlerOptions

from capture_timed_gazebo import Capture, TOPICS, MARGIN_NS, MAX_WALL_SECONDS, cleanup
from ros2_amr_nmpc_telemetry.benchmark_readiness import Readiness, TOPICS as PREARM_TOPICS
from ros2_amr_nmpc_telemetry.timed_benchmark import SCHEMA, read_report

PREARM_WALL_SECONDS = 45
PLANT = ["ros2", "launch", "ros2_amr_nmpc_telemetry",
         "amr_gazebo_readiness_plant.launch.py", "gui:=false", "rviz:=false"]
CONTROLLER = ["ros2", "run", "ros2_amr_nmpc_telemetry", "adaptive_controller_cpp_node",
              "--ros-args", "-p", "use_sim_time:=true", "-p", "control_rate_hz:=25.0"]


class ReadyCapture(Capture):
    def __init__(self, file):
        self.readiness = Readiness()
        self.armed = False
        super().__init__(file)

    def write(self, record):
        super().write(record)
        if not self.armed:
            self.readiness.observe(record)

    def prearm_snapshot(self):
        graph = {t: self.count_publishers(t) for t in PREARM_TOPICS}
        matched = {s.topic_name: s.get_publisher_count() for s in self.subscriptions
                   if s.topic_name in PREARM_TOPICS}
        controller = {t: self.count_publishers(t) for t in ("/cmd_vel", "/controller/telemetry_json")}
        return self.readiness.snapshot(graph, matched, controller)


def save(path, data):
    with path.open("x") as stream:
        json.dump(data, stream, indent=2, allow_nan=False)
        stream.write("\n")


def capture(out, revision, cancelled, duration_seconds=10):
    if type(duration_seconds) is not int or duration_seconds not in (10, 30):
        raise ValueError("duration must be exactly 10 or 30 simulated seconds")
    window_ns = duration_seconds * 1_000_000_000
    out.mkdir()
    raw_path, manifest_path = out / "records.jsonl", out / "manifest.json"
    plant = controller = probe = None
    snapshot = None
    reason = None
    publisher_counts = {}
    first_ref = first_elapsed = None
    latest_clock = 0
    controller_started = False
    controller_cleanup = plant_cleanup = False
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    with raw_path.open("x") as raw, (out / "plant.log").open("x") as plant_log, (out / "controller.log").open("x") as controller_log:
        try:
            probe = ReadyCapture(raw)
            quiet_until = time.monotonic() + 0.75
            while time.monotonic() < quiet_until:
                if cancelled[0]:
                    raise RuntimeError("capture cancelled")
                rclpy.spin_once(probe, timeout_sec=0.05)
            if any(probe.count_publishers(t) for t in (*TOPICS, "/cmd_vel")) or probe.records:
                raise RuntimeError("existing publishers in dedicated domain; refused to launch")
            plant = subprocess.Popen(PLANT, stdout=plant_log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic() + PREARM_WALL_SECONDS
            next_check = 0
            while time.monotonic() < deadline:
                if cancelled[0]:
                    raise RuntimeError("capture cancelled")
                rclpy.spin_once(probe, timeout_sec=0.02)
                if plant.poll() is not None:
                    raise RuntimeError("plant exited before readiness")
                if probe.readiness.failures:
                    snapshot = probe.prearm_snapshot()
                    raise RuntimeError("pre-arm evidence invalid: " + ",".join(snapshot["failures"]))
                if time.monotonic() >= next_check:
                    snapshot = probe.prearm_snapshot()
                    next_check = time.monotonic() + 0.05
                    if snapshot["failures"]:
                        raise RuntimeError("pre-arm evidence invalid: " + ",".join(snapshot["failures"]))
                    if snapshot["passed"]:
                        # Persist proof before the first and only controller launch. No
                        # metric, phase, or error has been computed or used to arm.
                        raw.flush()
                        save(out / "readiness-decision.json", snapshot)
                        probe.armed = True
                        break
            else:
                raise RuntimeError("pre-arm deadline expired; controller not started")
            if cancelled[0]:
                raise RuntimeError("capture cancelled")
            controller = subprocess.Popen(CONTROLLER, stdout=controller_log, stderr=subprocess.STDOUT,
                                          start_new_session=True)
            controller_started = True
            deadline = time.monotonic() + MAX_WALL_SECONDS
            while time.monotonic() < deadline:
                if cancelled[0]:
                    raise RuntimeError("capture cancelled")
                rclpy.spin_once(probe, timeout_sec=0.02)
                if plant.poll() is not None or controller.poll() is not None:
                    raise RuntimeError("owned process exited before measurement completed")
                if probe.first_ref_ns is not None:
                    if probe.first_ref_ns <= snapshot["streams"]["clock"]["last_ns"]:
                        raise RuntimeError("first active reference not after proved pre-arm clock")
                    if probe.latest_clock_ns >= probe.first_ref_ns + window_ns + MARGIN_NS:
                        publisher_counts = {t: probe.count_publishers(t) for t in TOPICS}
                        if not all(n == 1 for n in publisher_counts.values()):
                            raise RuntimeError("expected one publisher for each source")
                        break
            else:
                raise RuntimeError("wall deadline expired before fixed sim-time window")
        except (Exception, KeyboardInterrupt) as exc:
            reason = str(exc) or type(exc).__name__
        finally:
            try:
                if probe is not None:
                    first_ref = probe.first_ref_ns
                    first_elapsed = probe.first_ref_elapsed_sec
                    latest_clock = probe.latest_clock_ns
                    if snapshot is None or not probe.armed:
                        snapshot = probe.prearm_snapshot()
                    probe.destroy_node()
                if rclpy.ok():
                    rclpy.shutdown()
            except Exception as exc:
                reason = reason or f"recorder shutdown failed: {exc}"
            finally:
                controller_cleanup = cleanup(controller)
                plant_cleanup = cleanup(plant)
    if cancelled[0]:
        reason = reason or "capture cancelled"
    if not (out / "readiness-decision.json").exists():
        save(out / "readiness-decision.json", snapshot)
    save(out / "readiness-outcome.json", dict(
        controller_started=controller_started, plant_cleanup=plant_cleanup,
        controller_cleanup=controller_cleanup, first_reference_ns=first_ref, failure=reason))
    cleanup_ok = controller_cleanup and plant_cleanup
    start = first_ref if first_ref is not None else 1
    manifest = {
        "schema": SCHEMA, "source_revision": revision,
        "simulation": "staged readiness plant launch then checkout C++ controller, nominal, headless, one capture",
        "capture_status": "complete" if reason is None and cleanup_ok else "incomplete",
        "capture_failure": reason, "owned_process_cleanup": cleanup_ok,
        "publisher_counts": publisher_counts, "window_start_ns": start, "window_end_ns": start + window_ns,
        "window_policy": f"first captured positive active C++ telemetry tick; score {duration_seconds} sim seconds",
        "first_reference_elapsed_sec": first_elapsed, "last_seen_clock_ns": latest_clock,
        "max_truth_gap_ns": 80_000_000, "max_query_gap_ns": 250_000_000,
        "min_pairs": 100, "min_coverage": 0.90, "origin_tolerance_m": 0.10,
        "truth_pose_contract": "Gazebo OdometryPublisher odom/base_link, planar spawn x=y=yaw=0",
        "estimate_pose_contract": "EKF publication stamp, odom/base_link; not sensor acquisition time",
        "reference_contract": "actual controller JSON x_ref/y_ref and stamp_sec, frame inferred from source",
    }
    save(manifest_path, manifest)
    report = read_report(raw_path, manifest_path)
    save(out / "report.json", report)
    print(json.dumps(report, indent=2))
    return 0 if report["passed"] else 1


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--revision", required=True)
    p.add_argument("--duration-seconds", type=int, choices=(10, 30), default=10)
    p.add_argument("--simulation-only", action="store_true", required=True)
    args = p.parse_args()
    if not re.fullmatch("[0-9a-f]{40}", args.revision):
        p.error("full source revision required")
    if not (os.environ.get("ROS_DOMAIN_ID") and os.environ.get("ROS_LOCALHOST_ONLY") == "1"
            and os.environ.get("GZ_PARTITION")):
        p.error("dedicated ROS_DOMAIN_ID, ROS_LOCALHOST_ONLY=1 and GZ_PARTITION required")
    cancelled = [False]
    def request(_signum, _frame):
        cancelled[0] = True
    old = {sig: signal.signal(sig, request) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        return capture(args.output, args.revision, cancelled, args.duration_seconds)
    finally:
        for sig, handler in old.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    raise SystemExit(main())
