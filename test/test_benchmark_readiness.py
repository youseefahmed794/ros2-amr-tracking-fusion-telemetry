"""Offline pre-arm protocol and unchanged-launch fixtures."""
import ast
from pathlib import Path

import pytest

from ros2_amr_nmpc_telemetry.benchmark_readiness import Readiness, TOPICS


def row(kind, stamp, x=0.0, frame="odom"):
    return dict(kind=kind, stamp_ns=stamp, x=x, y=0.0, frame_id=frame, child_frame_id="base_link")


def fill(r, duration=1020, **kw):
    for t in range(20, duration+1, 20):
        for kind in ("clock", "truth", "estimate"):
            r.observe(row(kind, t*1_000_000, **kw))


def snap(r, graph=None, matched=None, controller=None):
    return r.snapshot(graph or dict.fromkeys(TOPICS, 1), matched or dict.fromkeys(TOPICS, 1),
                      controller or {"/cmd_vel": 0, "/controller/telemetry_json": 0})


def test_exact_prearm_overlap_and_matches_required():
    r = Readiness()
    fill(r, 1000)
    assert not snap(r)["passed"]
    for kind in ("clock", "truth", "estimate"):
        r.observe(row(kind, 1020_000_000))
    assert snap(r)["passed"]
    assert snap(r)["common_end_ns"]-snap(r)["common_start_ns"] == 1_000_000_000
    assert not snap(r, matched={t: 0 for t in TOPICS})["passed"]
    assert not snap(r, graph={t: 2 for t in TOPICS})["passed"]


@pytest.mark.parametrize("kind,stamp,x,frame", [
    ("truth", 1040_000_000, 0.101, "odom"),
    ("estimate", 1040_000_000, 0, "map"),
    ("truth", 1020_000_000, 0, "odom"),
    ("clock", 900_000_000, 0, "odom"),
    ("truth", 1200_000_000, 0, "odom"),
    ("estimate", 1040_000_000, float("nan"), "odom"),
    ("reference", 1040_000_000, 0, "odom"),
])
def test_invalid_prefix_latches_failure(kind, stamp, x, frame):
    r = Readiness()
    fill(r)
    r.observe(row(kind, stamp, x, frame))
    assert not snap(r)["passed"] and snap(r)["failures"]


def test_no_controller_before_arm_and_no_graph_only_proof():
    r = Readiness()
    assert not snap(r)["passed"]
    fill(r)
    assert not snap(r, controller={"/cmd_vel": 1, "/controller/telemetry_json": 0})["passed"]
    assert "controller_present_before_arm" in snap(r)["failures"]


def test_plant_launch_diff_excludes_exactly_controller_node():
    root = Path(__file__).resolve().parents[1]
    def nodes(name):
        tree = ast.parse((root / "launch" / name).read_text())
        f = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == "launch_nodes")
        return next(n.value.elts for n in f.body if isinstance(n, ast.Return))
    original = nodes("amr_gazebo.launch.py")
    candidate = nodes("amr_gazebo_readiness_plant.launch.py")
    omitted = [n for n in original if "adaptive_controller_cpp_node" in ast.dump(n)]
    assert len(omitted) == 1
    assert [ast.dump(n) for n in original if n not in omitted] == [ast.dump(n) for n in candidate]
    assert "control_rate_hz" in ast.dump(omitted[0]) and "25.0" in ast.dump(omitted[0])


def test_readiness_decision_replay_requires_proof_and_active_after_arm(tmp_path):
    import json
    from scripts.verify_readiness_decision import verify
    r = Readiness()
    rows = []
    for t in range(20, 1021, 20):
        for kind in ("clock", "truth", "estimate"):
            sample = row(kind, t*1_000_000)
            rows.append(sample)
            r.observe(sample)
    decision = snap(r)
    assert decision["passed"]
    rows.append(row("reference", 1060_000_000))
    (tmp_path / "records.jsonl").write_text("\n".join(json.dumps(x) for x in rows))
    (tmp_path / "readiness-decision.json").write_text(json.dumps(decision))
    outcome = dict(controller_started=True, first_reference_ns=1060_000_000,
                   plant_cleanup=True, controller_cleanup=True, failure=None)
    (tmp_path / "readiness-outcome.json").write_text(json.dumps(outcome))
    assert verify(tmp_path)["proved"]
    decision["matched_publisher_counts"][TOPICS[0]] = 0
    (tmp_path / "readiness-decision.json").write_text(json.dumps(decision))
    assert not verify(tmp_path)["proved"]
