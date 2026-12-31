"""Unit, archive-equivalence, and CLI regression tests for the multi-trajectory digital twin experiment."""

import importlib.util
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

from ros2_amr_nmpc_telemetry.twin_experiment import (
    ExcitationGatedTwin,
    NoTractionTwin,
    get_trajectory_fn,
    paired_bootstrap_ci,
    run_paired_trial,
    verify_frozen_archive_hashes,
)

ROOT = Path(__file__).resolve().parents[1]


def test_frozen_archive_hashes_remain_intact():
    hashes = verify_frozen_archive_hashes(ROOT)
    assert len(hashes) == 8


@pytest.mark.parametrize("archive_variant,regime", [
    ("matched", "slip_matched"),
    ("linear-only", "slip_linear_only"),
    ("yaw-only", "slip_yaw_only"),
    ("half-linear", "slip_half_linear"),
])
def test_runner_matches_frozen_figure_eight_archive_at_1e_12(archive_variant, regime):
    """Ensure additive runner reproduces archived figure-eight seed 1201 metrics to 1e-12 without monkeypatching."""
    archive = ROOT / "docs/research/twin-audit-2026-11-22"
    full_ref = {
        (r["variant"], r["seed"]): r
        for r in json.loads((archive / "twin_model_mismatch_evidence.json").read_text())["trials"]
    }
    abl_ref = {
        (r["variant"], r["seed"]): r
        for r in json.loads((archive / "traction_ablation_evidence.json").read_text())["trials"]
    }

    res = run_paired_trial("figure_eight", regime, seed=1201, duration=30.0)
    expected_full = full_ref[(archive_variant, 1201)]
    expected_abl = abl_ref[(archive_variant, 1201)]

    assert res["samples"] == expected_full["samples"]
    assert res["ekf_rmse_m"] == pytest.approx(expected_full["ekf_localization_rmse_m"], rel=0.0, abs=1e-12)
    assert res["full_twin_rmse_m"] == pytest.approx(expected_full["twin_localization_rmse_m"], rel=0.0, abs=1e-12)
    assert res["no_traction_twin_rmse_m"] == pytest.approx(
        expected_abl["no_traction_twin_localization_rmse_m"], rel=0.0, abs=1e-12
    )


def test_excitation_gated_twin_validation_and_timestamp_rejection():
    with pytest.raises(ValueError):
        ExcitationGatedTwin(coupling_shrinkage=1.5)
    with pytest.raises(ValueError):
        ExcitationGatedTwin(gate_omega_ref=0.0)

    twin = ExcitationGatedTwin()
    r0 = twin.update(0.0, 0.5, 0.2, 0.2)
    assert r0["valid"] is True
    # Duplicate and out-of-order timestamps must be rejected without mutating state
    r_dup = twin.update(0.0, 1.0, 1.0, 1.0)
    assert r_dup["valid"] is False and twin.x == 0.0
    r_back = twin.update(-0.02, 1.0, 1.0, 1.0)
    assert r_back["valid"] is False and twin.x == 0.0
    # Non-finite wheel readings rejected cleanly
    r_nan = twin.update(0.02, math.nan, 0.2, 0.2)
    assert r_nan["valid"] is False and twin.x == 0.0


def test_zero_rotational_excitation_suppresses_traction_scaling():
    twin = ExcitationGatedTwin(threshold=0.030, coupling_shrinkage=0.55, gate_omega_ref=0.25)
    # Calibrate 2.0 s at zero wheel yaw rate and zero bias
    for i in range(105):
        out = twin.update(i * 0.02, 0.60, 0.0, 0.0)
    # Inject gyro jump (creating yaw residual alarm while wheel_w remains 0)
    for i in range(105, 140):
        out = twin.update(i * 0.02, 0.60, 0.0, -0.08)
    assert out["slip"] is True
    assert out["excitation_weight"] == pytest.approx(0.0, abs=1e-12)
    assert out["traction"] == pytest.approx(1.0, abs=1e-12)


def test_imu_dropout_wheel_fallback_preserves_pose_propagation():
    twin = ExcitationGatedTwin()
    no_tr = NoTractionTwin()
    for i in range(60):
        t = i * 0.02
        # 35 missing IMU packets = 0.70 s (> 0.50 s max dt gap in un-fallback twins)
        gyro = math.nan if 10 <= i < 45 else 0.20
        out_g = twin.update(t, 0.50, 0.20, gyro)
        out_n = no_tr.update(t, 0.50, 0.20, gyro)
        if 10 <= i < 45:
            assert out_g["valid"] is True and out_g["imu_fallback"] is True
            assert out_n["valid"] is False
    assert twin.imu_fallback_steps == 35
    # Gated twin propagated through all 59 intervals of 0.02s at 0.5 m/s (~0.57 m chord)
    assert math.hypot(twin.x, twin.y) > 0.54
    assert math.hypot(no_tr.x, no_tr.y) < 0.28


def test_yaw_only_mismatch_reduced_and_matched_gain_preserved():
    yaw_only = run_paired_trial("constant_circle", "slip_yaw_only", seed=2001)
    assert yaw_only["gated_twin_rmse_m"] < yaw_only["full_twin_rmse_m"]

    matched = run_paired_trial("constant_circle", "slip_matched", seed=2001)
    assert matched["gated_twin_rmse_m"] < matched["no_traction_twin_rmse_m"]
    assert matched["gated_twin_rmse_m"] < matched["ekf_rmse_m"]


def test_trajectories_smooth_and_bootstrap_deterministic():
    for name in ("figure_eight", "constant_circle", "warehouse_stadium", "straight_line"):
        fn = get_trajectory_fn(name)
        p0 = fn(0.0)
        p1 = fn(15.0)
        assert len(p0) == 5 and all(math.isfinite(x) for x in (*p0, *p1))

    ci1 = paired_bootstrap_ci([-0.3, -0.2, -0.4, -0.1], n_boot=500, rng_seed=99)
    ci2 = paired_bootstrap_ci([-0.3, -0.2, -0.4, -0.1], n_boot=500, rng_seed=99)
    assert ci1 == ci2 and ci1["ci95_high"] < 0.0


def test_cli_runner_smoke(tmp_path):
    out_dir = tmp_path / "twin_study"
    md_out = tmp_path / "EXPERIMENT.md"
    proc = subprocess.run(
        [
            sys.executable, "-B", str(ROOT / "scripts/run_twin_experiment.py"),
            "--output-dir", str(out_dir),
            "--seeds", "2001", "2002",
            "--report-md", str(md_out),
        ],
        capture_output=True,
        text=True,
    )
    assert proc.returncode == 0, proc.stderr
    summary = json.loads((out_dir / "summary.json").read_text())
    assert summary["metadata"]["trial_count"] == 4 * 7 * 2
    assert summary["metadata"]["frozen_archive_intact"] is True
    assert (out_dir / "trials.csv").is_file()
    assert (out_dir / "comparison.png").is_file()
    assert md_out.is_file()
    report = (out_dir / "REPORT.md").read_text()
    assert "`56` paired trials (`224` estimator evaluations)" in report
    assert "seeds (`2`): `2001, 2002`" in report
    assert "Non-reference configuration" in report
    assert "Hypothesis Checks (`2` Seeds" in report
    assert "`20` Seeds `2001..2020`" not in report
    assert "docs/experiments_twin_generalization" not in report

def _load_study_runner():
    spec = importlib.util.spec_from_file_location(
        "study_runner_under_test", ROOT / "scripts" / "run_twin_experiment.py"
    )
    runner = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(runner)
    return runner


@pytest.mark.parametrize("case, error", [
    ("existing_dir", FileExistsError),
    ("existing_report", FileExistsError),
    ("report_inside_output", ValueError),
    ("duplicate_seeds", ValueError),
    ("empty_seeds", ValueError),
    ("negative_seed", ValueError),
    ("short_duration", ValueError),
    ("nonfinite_duration", ValueError),
])
def test_study_preflight_preserves_evidence(tmp_path, monkeypatch, case, error):
    runner = _load_study_runner()
    def unexpected(*args, **kwargs):
        pytest.fail("invalid run reached the archived source check or simulation")
    monkeypatch.setattr(runner, "verify_frozen_archive_hashes", unexpected)
    monkeypatch.setattr(runner, "run_paired_trial", unexpected)

    out = tmp_path / "study"
    report = tmp_path / "report.md"
    seeds = [2001, 2002]
    duration = 30.0
    if case == "existing_dir":
        out.mkdir()
        (out / "summary.json").write_bytes(b"archived summary")
    elif case == "existing_report":
        report.write_bytes(b"archived report")
    elif case == "report_inside_output":
        report = out / "summary.json"
    elif case == "duplicate_seeds":
        seeds = [2001, 2001]
    elif case == "empty_seeds":
        seeds = []
    elif case == "negative_seed":
        seeds = [-1, 2001]
    elif case == "short_duration":
        duration = 15.0
    elif case == "nonfinite_duration":
        duration = math.nan

    with pytest.raises(error):
        runner.run_study(out, seeds, duration, report)
    if case == "existing_dir":
        assert (out / "summary.json").read_bytes() == b"archived summary"
    else:
        assert not out.exists()
    if case == "existing_report":
        assert report.read_bytes() == b"archived report"
    else:
        assert not report.exists()


def test_cli_requires_explicit_output_path(monkeypatch):
    runner = _load_study_runner()
    monkeypatch.setattr(sys, "argv", ["run_twin_experiment.py"])
    monkeypatch.setattr(runner, "run_study", lambda *a, **k: pytest.fail("must not run"))
    with pytest.raises(SystemExit) as exc:
        runner.main()
    assert exc.value.code == 2


def test_report_writer_refuses_existing_file(tmp_path):
    runner = _load_study_runner()
    payload = json.loads((ROOT / "docs/experiments_twin_generalization/summary.json").read_text())
    report = tmp_path / "REPORT.md"
    report.write_bytes(b"archived report")
    with pytest.raises(FileExistsError):
        runner.write_study_markdown(report, payload, "comparison.png")
    assert report.read_bytes() == b"archived report"
