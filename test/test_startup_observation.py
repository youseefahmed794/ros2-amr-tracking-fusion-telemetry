"""Bounded diagnostics tests; no ROS/hardware or motion required."""
import csv
import json
import os
from pathlib import Path
import subprocess

from ros2_amr_nmpc_telemetry.startup_observation import SparseStartupTrace
from scripts.summarize_startup_diagnostics import summarize


def test_disabled_trace_does_not_store_or_write():
    trace = SparseStartupTrace()
    trace.observe("control", "active")
    trace.save()
    assert not trace.events and not trace.last


def test_sparse_transitions_bound_and_timestamps(tmp_path):
    path = tmp_path / "trace.json"
    trace = SparseStartupTrace(path, limit=3)
    trace.observe("control", "stop", source_ns=1)
    for _ in range(50):
        trace.observe("control", "stop", source_ns=2)
    trace.observe("control", "active", source_ns=3)
    trace.observe("control", "stop", source_ns=4)
    trace.observe("control", "active", source_ns=5)
    trace.save()
    data = json.loads(path.read_text())
    assert [e["source_ns"] for e in data["events"]] == [1, 3, 4]
    assert data["dropped_transitions"] == 1
    times = [e["monotonic_ns"] for e in data["events"]]
    assert times == sorted(times) and all(t > 0 for t in times)


def test_missing_milestones_stay_unknown(tmp_path):
    trace = SparseStartupTrace(tmp_path / "observer-startup.json")
    trace.observe("clock_first", "first_received", source_ns=3)
    trace.save()
    result = summarize(tmp_path)
    assert not result["complete_files"]
    assert result["milestones"]["observer_first_clock"]["source_ns"] == 3
    assert result["milestones"]["ekf_first_published"] is None


def test_cpp_sparse_trace_bounded_and_separate_clocks(tmp_path):
    source = tmp_path / "fixture.cpp"
    source.write_text(r'''
#include "ros2_amr_nmpc_telemetry/startup_trace.hpp"
int main() {
  amr_control::StartupTrace t;
  t.record(0, "controller_initialized", 0);
  for (int i=0;i<25;i++) t.record(1, "odom_accepted", 20+i, 10+i, 0.01);
  for (int i=0;i<150;i++) t.record(2, i%2 ? "active" : "stop_dt_nonpositive", i, 1, 0.01, 0.0);
}
''')
    binary = tmp_path / "fixture"
    root = Path(__file__).resolve().parents[1]
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Wpedantic", "-pthread",
                    "-I", str(root / "include"), str(source), "-o", str(binary)], check=True)
    env = dict(os.environ, AMR_STARTUP_DIAGNOSTICS_DIR=str(tmp_path))
    subprocess.run([str(binary)], env=env, check=True)
    lines = (tmp_path / "controller-startup.csv").read_text().splitlines()
    rows = list(csv.DictReader(lines[:-1]))
    assert len(rows) == 128
    assert sum(r["reason"] == "odom_accepted" for r in rows) == 1
    assert rows[1]["ros_ns"] == "20" and rows[1]["source_ns"] == "10"
    assert int(rows[1]["steady_ns"]) > 0
    assert lines[-1] == "# dropped_transitions=24"
