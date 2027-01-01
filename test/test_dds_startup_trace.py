"""Synthetic DDS payloads and first-receive trace tests; no ROS or robot."""
import csv
import json
import os
from pathlib import Path
import subprocess

from ros2_amr_nmpc_telemetry.startup_observation import SparseStartupTrace
from scripts.summarize_dds_diagnostics import summarize


def compile_fixture(tmp_path):
    source = tmp_path / "fixture.cpp"
    source.write_text(r'''
#include "ros2_amr_nmpc_telemetry/dds_startup_trace.hpp"
int main() {
  amr_control::DdsStartupTrace t;
  t.record("subscription_created", 0);
  t.record("subscription_matched_callback", 10, -1, 1, 1, 1, 1);
  for (int i=0;i<25;i++) t.first_receive(20+i, 10+i);
  t.record("subscription_matched_callback", 30, -1, 0, 1, -1, 0);
}
''')
    root = Path(__file__).resolve().parents[1]
    binary = tmp_path / "fixture"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Wpedantic", "-pthread",
                    "-I", str(root / "include"), str(source), "-o", str(binary)], check=True)
    return binary


def test_cpp_first_receive_and_match_counts(tmp_path):
    binary = compile_fixture(tmp_path)
    env = dict(os.environ, AMR_STARTUP_DIAGNOSTICS_DIR=str(tmp_path), AMR_DDS_DIAGNOSTICS="1")
    subprocess.run([str(binary)], env=env, check=True)
    lines = (tmp_path / "controller-dds.csv").read_text().splitlines()
    rows = list(csv.DictReader(lines[:-1]))
    assert len(rows) == 4 and lines[-1] == "# dropped_events=0"
    first = [r for r in rows if r["event"] == "first_odom_callback_entry"]
    assert len(first) == 1 and first[0]["ros_ns"] == "20" and first[0]["source_ns"] == "10"
    assert rows[-1]["current_count_change"] == "-1"
    ekf = SparseStartupTrace(tmp_path / "ekf-dds.json")
    ekf.observe("publisher_matched_callback", "1:1:1:1", ros_ns=1, current_count=1)
    ekf.observe("first_publication_snapshot", "post_publish_count", source_ns=5, matched_subscriber_count=1)
    ekf.save()
    r = summarize(tmp_path)
    assert r["complete"]
    assert r["controller_first_receive_entry"]["source_ns"] == "10"
    assert r["ekf_first_post_publish_count"]["matched_subscriber_count"] == 1


def test_no_match_event_is_explicitly_incomplete(tmp_path):
    ekf = SparseStartupTrace(tmp_path / "ekf-dds.json")
    ekf.observe("publisher", "matched_event_unsupported")
    ekf.save()
    r = summarize(tmp_path)
    assert not r["complete"]
    assert r["controller_first_receive_entry"] is None
    assert r["ekf_first_positive_match_callback"] is None


def test_disabled_cpp_does_not_write(tmp_path):
    binary = compile_fixture(tmp_path)
    env = dict(os.environ, AMR_STARTUP_DIAGNOSTICS_DIR=str(tmp_path), AMR_DDS_DIAGNOSTICS="0")
    subprocess.run([str(binary)], env=env, check=True)
    assert not (tmp_path / "controller-dds.csv").exists()


def test_cpp_trace_cap_retains_first_events(tmp_path):
    source = tmp_path / "cap.cpp"
    source.write_text(r'''
#include "ros2_amr_nmpc_telemetry/dds_startup_trace.hpp"
int main() {
  amr_control::DdsStartupTrace t;
  for (int i=0;i<145;i++) t.record("subscription_matched_callback", i, -1, 1, i, 1, 1);
}
''')
    root = Path(__file__).resolve().parents[1]
    binary = tmp_path / "cap"
    subprocess.run(["g++", "-std=c++17", "-Wall", "-Wextra", "-Wpedantic", "-pthread",
                    "-I", str(root / "include"), str(source), "-o", str(binary)], check=True)
    subprocess.run([str(binary)], env=dict(os.environ, AMR_STARTUP_DIAGNOSTICS_DIR=str(tmp_path),
                                           AMR_DDS_DIAGNOSTICS="1"), check=True)
    lines = (tmp_path / "controller-dds.csv").read_text().splitlines()
    rows = list(csv.DictReader(lines[:-1]))
    assert len(rows) == 128 and rows[0]["ros_ns"] == "0" and rows[-1]["ros_ns"] == "127"
    assert lines[-1] == "# dropped_events=17"
