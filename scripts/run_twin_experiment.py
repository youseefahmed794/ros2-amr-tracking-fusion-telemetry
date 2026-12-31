#!/usr/bin/env python3
"""Execute the 560-trial multi-trajectory & multi-fault AMR Digital Twin experiment.

Compares four paired estimators on identical 50 Hz wheel + raw-gyro streams:
  - B1: VelocityEKF (6-state consider-EKF baseline)
  - B2: NoTractionTwin (bias-corrected gyro heading + unscaled wheel speed)
  - M1: AMRDigitalTwin / FullTwin (frozen audited yaw-traction digital twin)
  - M2: ExcitationGatedTwin (rotational-SNR shrinkage + IMU-dropout wheel fallback)

Verifies that all 8 frozen archive-locked files remain byte-for-byte unmodified.
"""

import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys
from typing import Dict, List

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from ros2_amr_nmpc_telemetry.twin_experiment import (  # noqa: E402
    REGIME_NAMES,
    REGIME_SPECS,
    TRAJECTORY_NAMES,
    paired_bootstrap_ci,
    run_paired_trial,
    verify_frozen_archive_hashes,
)


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def generate_comparison_figure(out_png: Path, cell_summaries: List[Dict[str, object]], rep_trace: Dict[str, object]) -> None:
    os.environ.setdefault("MPLCONFIGDIR", "/tmp/mpl-twin-exp")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    by_cell = {(c["trajectory"], c["regime"]): c for c in cell_summaries}
    fig, axes = plt.subplots(2, 2, figsize=(14.5, 9.5), dpi=160)
    methods = [
        ("ekf_mean_rmse_m", "B1: VelocityEKF", "#64748b"),
        ("no_traction_mean_rmse_m", "B2: NoTractionTwin", "#0284c7"),
        ("full_twin_mean_rmse_m", "M1: FullTwin (Audited)", "#d97706"),
        ("gated_twin_mean_rmse_m", "M2: ExcitationGatedTwin", "#16a34a"),
    ]
    short_regimes = ["nom", "match", "half-lin", "lin-only", "yaw-only", "imu-drop", "bias-step"]

    for ax, traj in zip(axes.flat, TRAJECTORY_NAMES):
        x = np.arange(len(REGIME_NAMES))
        width = 0.20
        for idx, (m_key, label, color) in enumerate(methods):
            vals = [float(by_cell[(traj, reg)][m_key]) for reg in REGIME_NAMES]
            ax.bar(x + (idx - 1.5) * width, vals, width=width, label=label, color=color, edgecolor="white", linewidth=0.5)
        ax.set_title(f"Trajectory: {traj.replace('_', ' ').title()}", fontsize=11, fontweight="bold")
        ax.set_xticks(x)
        ax.set_xticklabels(short_regimes, fontsize=8.5, rotation=18)
        ax.set_ylabel("Planar Localization RMSE [m]", fontsize=9.5)
        ax.grid(axis="y", linestyle="--", alpha=0.35)
        if traj == TRAJECTORY_NAMES[0]:
            ax.legend(fontsize=8.2, loc="upper right", framealpha=0.92)

    fig.suptitle(
        "AMR Offline Digital Twin Study: Trajectory Excitation & Slip/Fault Model Mismatch (Mean Planar RMSE)",
        fontsize=13,
        fontweight="bold",
        y=0.98,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.955))
    out_png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_png)
    plt.close(fig)


def evaluate_hypotheses(cell_summaries: List[Dict[str, object]]) -> Dict[str, Dict[str, object]]:
    by_cell = {(c["trajectory"], c["regime"]): c for c in cell_summaries}

    # H1: Matched slip helps under persistent turning (constant_circle & figure_eight),
    # while straight_line matched and all linear_only cells show ~0 full-vs-no-traction gain.
    circle_match = by_cell[("constant_circle", "slip_matched")]["full_minus_no_traction_ci95"]
    fig8_match = by_cell[("figure_eight", "slip_matched")]["full_minus_no_traction_ci95"]
    straight_match = by_cell[("straight_line", "slip_matched")]["full_minus_no_traction_ci95"]
    linear_only_max_gain = max(
        abs(by_cell[(tr, "slip_linear_only")]["full_minus_no_traction_ci95"]["mean"])
        for tr in TRAJECTORY_NAMES
    )
    h1_pass = (
        circle_match["ci95_high"] < 0.0
        and fig8_match["ci95_high"] < 0.0
        and abs(straight_match["mean"]) < 0.02
        and linear_only_max_gain < 0.01
    )

    # H2: On turning trajectories under slip_yaw_only, FullTwin harms RMSE vs NoTractionTwin,
    # and ExcitationGatedTwin cuts FullTwin's excess yaw-only RMSE by >= 40% while still beating
    # NoTractionTwin on slip_matched and slip_half_linear.
    turning_trajs = ("figure_eight", "constant_circle", "warehouse_stadium")
    yaw_excess_reductions = {}
    matched_gated_gains = {}
    for tr in turning_trajs:
        c_yaw = by_cell[(tr, "slip_yaw_only")]
        full_excess = c_yaw["full_twin_mean_rmse_m"] - c_yaw["no_traction_mean_rmse_m"]
        gated_excess = c_yaw["gated_twin_mean_rmse_m"] - c_yaw["no_traction_mean_rmse_m"]
        red = 1.0 - (gated_excess / full_excess) if full_excess > 1e-6 else 0.0
        yaw_excess_reductions[tr] = round(red, 4)
        matched_gated_gains[tr] = round(
            by_cell[(tr, "slip_matched")]["gated_minus_no_traction_ci95"]["mean"], 4
        )
    h2_pass = (
        all(r >= 0.40 for r in yaw_excess_reductions.values())
        and all(by_cell[(tr, "slip_matched")]["gated_minus_no_traction_ci95"]["ci95_high"] < 0.0 for tr in turning_trajs)
        and all(by_cell[(tr, "slip_half_linear")]["gated_minus_no_traction_ci95"]["ci95_high"] < 0.0 for tr in turning_trajs)
    )

    # H3: Gyro bias step (+0.035 rad/s at t=12s, zero wheel slip) triggers false slip alarms across all trajectories.
    bias_step_alarm_fracs = {
        tr: round(by_cell[(tr, "sensor_gyro_bias_step")]["mean_alarm_fraction_in_window"], 4)
        for tr in TRAJECTORY_NAMES
    }
    h3_confirmed_limit = all(v > 0.50 for v in bias_step_alarm_fracs.values())

    # H4: IMU dropout [12, 16) s: ExcitationGatedTwin wheel-yaw fallback lowers localization RMSE vs FullTwin on all turning trajectories.
    imu_drop_improvements = {
        tr: round(by_cell[(tr, "sensor_imu_dropout")]["gated_minus_full_ci95"]["mean"], 4)
        for tr in turning_trajs
    }
    h4_pass = all(by_cell[(tr, "sensor_imu_dropout")]["gated_minus_full_ci95"]["ci95_high"] < 0.0 for tr in turning_trajs)

    return {
        "H1_rotational_observability_boundary": {
            "confirmed": bool(h1_pass),
            "constant_circle_matched_delta_m": round(circle_match["mean"], 4),
            "figure_eight_matched_delta_m": round(fig8_match["mean"], 4),
            "straight_line_matched_delta_m": round(straight_match["mean"], 4),
            "max_abs_linear_only_delta_m": round(linear_only_max_gain, 6),
        },
        "H2_asymmetric_yaw_only_shrinkage_mitigation": {
            "confirmed": bool(h2_pass),
            "yaw_only_excess_error_reduction_fraction": yaw_excess_reductions,
            "matched_slip_gated_minus_no_traction_m": matched_gated_gains,
        },
        "H3_gyro_bias_step_unidentifiability_limit": {
            "confirmed": bool(h3_confirmed_limit),
            "false_alarm_fraction_in_window_by_trajectory": bias_step_alarm_fracs,
        },
        "H4_imu_dropout_wheel_fallback_resilience": {
            "confirmed": bool(h4_pass),
            "gated_minus_full_rmse_m_on_turning_trajectories": imu_drop_improvements,
        },
    }


def write_study_markdown(md_path: Path, payload: Dict[str, object], fig_rel_link: str) -> None:
    meta = payload["metadata"]
    hyps = payload["hypothesis_verdicts"]
    cells = payload["cell_summaries"]
    full_reference = (
        meta["seeds"] == list(range(2001, 2021))
        and meta["duration_s"] == 30.0
    )

    lines = [
        "# Defined Digital Twin Experiment: Trajectory Excitation, Slip Coupling Mismatch, and Sensor Fault Boundaries",
        "",
        "> [!IMPORTANT]",
        f"> **Simulation Scope & Frozen Archive Integrity**: This run contains `{meta['trial_count']:,}` paired trials (`{meta['estimator_evaluations']:,}` estimator evaluations).",
        f"> Duration: `{meta['duration_s']:g} s`; seeds (`{len(meta['seeds'])}`): `{', '.join(map(str, meta['seeds']))}`.",
        "> Reference study configuration." if full_reference else "> **Non-reference configuration:** these results are not the archived 560-trial study.",
        "> are deterministic offline/simulated trials using the unchanged `DifferentialDrivePlant` (`dt = 0.01 s`, `50 Hz` wheel + raw-gyro streams).",
        "> **No physical robot hardware was used.** All 8 source files locked by `scripts/reproduce_twin_audit.py --verify-archive`",
        "> retain their exact archived SHA-256 hashes.",
        "",
        "## 1. Research Question & Hypothesis Checks",
        "",
        "**Research Question**: *Across distinct trajectory curvature regimes (figure-eight, constant-curvature circle, warehouse corridor-turn, and straight cruise) and heterogeneous slip/sensor-fault mechanisms (`matched`, `half-linear`, `linear-only`, `yaw-only` traction losses, `4 s` IMU dropout, and `+0.035 rad/s` gyro bias step), when does an offline wheel/IMU digital twin lower planar localization RMSE relative to a 6-state consider-EKF (`B1`) and an uncompensated gyro-heading mirror (`B2`), and can rotational-SNR shrinkage gating (`M2: ExcitationGatedTwin`) bound worst-case `yaw-only` degradation while preserving coupled-slip gains?*",
        "",
        "### Compared Estimators (Identical Paired `50 Hz` Sensor Packets; Ground Truth Used Strictly for Scoring)",
        "- **B1 — `VelocityEKF`**: Closed-loop 6-state consider-EKF (`[x, y, yaw, v, w, gyro_bias]`) fusing wheel `(v, w)` and raw gyro.",
        "- **B2 — `NoTractionTwin`**: Structural control integrating bias-corrected gyro heading (`w = gyro_w - bias`) with unscaled wheel linear speed (`v = wheel_v`).",
        "- **M1 — `AMRDigitalTwin` (`FullTwin`)**: Frozen audited twin scaling linear speed by raw yaw-inferred traction (`v = s_yaw * wheel_v`) during yaw-residual alarms (`threshold = 0.030 rad/s`).",
        "- **M2 — `ExcitationGatedTwin`**: Weights yaw-inferred traction correction by normalized rotational power $w_\\omega = \\frac{P_\\omega}{P_\\omega + \\omega_{\\text{ref}}^2}$ ($\\omega_{\\text{ref}} = 0.25\\,\\text{rad/s}$) and conservative coupling shrinkage $\\kappa = 0.55$: $s_{v,\\text{eff}} = 1 - \\kappa w_\\omega (1 - \\hat{s}_\\omega)$, plus wheel-odometry yaw fallback (`w = wheel_w`) when `gyro_w` packets drop (`NaN`).",
        "",
        f"### Hypothesis Checks (`{len(meta['seeds'])}` Seeds, `10,000`-Resample Paired Bootstrap 95% CIs)",
        "",
        "These verdicts state whether the coded criteria were met by this run. They do not establish physical validity or generalization. Small-seed runs are smoke checks, not independent statistical confirmation.",
        "",
        f"- **H1 (Rotational Observability Boundary) — `{'MET' if hyps['H1_rotational_observability_boundary']['confirmed'] else 'NOT MET'}`**: Full-minus-no-traction mean RMSE difference in matched slip: circle `{hyps['H1_rotational_observability_boundary']['constant_circle_matched_delta_m']:+.4f} m`, figure-eight `{hyps['H1_rotational_observability_boundary']['figure_eight_matched_delta_m']:+.4f} m`, straight `{hyps['H1_rotational_observability_boundary']['straight_line_matched_delta_m']:+.4f} m`; maximum absolute linear-only difference `{hyps['H1_rotational_observability_boundary']['max_abs_linear_only_delta_m']:.6f} m`.",
        f"- **H2 (Yaw-Only Harm & Shrinkage Mitigation) — `{'MET' if hyps['H2_asymmetric_yaw_only_shrinkage_mitigation']['confirmed'] else 'NOT MET'}`**: Yaw-only excess-error reduction fractions: `{hyps['H2_asymmetric_yaw_only_shrinkage_mitigation']['yaw_only_excess_error_reduction_fraction']}`; matched-slip gated-minus-no-traction mean RMSE differences: `{hyps['H2_asymmetric_yaw_only_shrinkage_mitigation']['matched_slip_gated_minus_no_traction_m']}` m.",
        f"- **H3 (Gyro-Bias Step Confounding Limit) — `{'MET' if hyps['H3_gyro_bias_step_unidentifiability_limit']['confirmed'] else 'NOT MET'}`**: False-alarm fractions in the bias-step window: `{hyps['H3_gyro_bias_step_unidentifiability_limit']['false_alarm_fraction_in_window_by_trajectory']}`.",
        f"- **H4 (IMU-Dropout Wheel-Yaw Fallback) — `{'MET' if hyps['H4_imu_dropout_wheel_fallback_resilience']['confirmed'] else 'NOT MET'}`**: Gated-minus-full mean RMSE differences on turning trajectories: `{hyps['H4_imu_dropout_wheel_fallback_resilience']['gated_minus_full_rmse_m_on_turning_trajectories']}` m.",
        "",
        f"![Multi-Trajectory Digital Twin Comparison]({fig_rel_link})",
        "",
        "---",
        "",
        f"## 2. Complete Paired Results Table (`{meta['trial_count']}` Runs = `{len(meta['trajectories'])}` Trajectories × `{len(meta['regimes'])}` Regimes × `{len(meta['seeds'])}` Seeds)",
        "",
        "| Trajectory | Regime | Mean \\|ω_w\\| [rad/s] | B1: EKF RMSE [m] | B2: No-Traction [m] | M1: FullTwin [m] | M2: GatedTwin [m] | M2 − B2 Paired 95% CI [m] | M2 − M1 Paired 95% CI [m] | Alarm Frac (Win) |",
        "|---|---|---:|---:|---:|---:|---:|:---:|:---:|---:|",
    ]

    for c in cells:
        ci_b2 = c["gated_minus_no_traction_ci95"]
        ci_m1 = c["gated_minus_full_ci95"]
        lines.append(
            f"| `{c['trajectory']}` | `{c['regime']}` | {c['mean_abs_wheel_omega_in_window_rad_s']:.3f} | "
            f"{c['ekf_mean_rmse_m']:.4f} | {c['no_traction_mean_rmse_m']:.4f} | "
            f"{c['full_twin_mean_rmse_m']:.4f} | **{c['gated_twin_mean_rmse_m']:.4f}** | "
            f"`[{ci_b2['ci95_low']:+.4f}, {ci_b2['ci95_high']:+.4f}]` | "
            f"`[{ci_m1['ci95_low']:+.4f}, {ci_m1['ci95_high']:+.4f}]` | "
            f"{c['mean_alarm_fraction_in_window']:.3f} |"
        )

    lines.extend([
        "",
        "---",
        "",
        "## 3. Reproducibility & Verification Commands",
        "",
        "```bash",
        "# 1. Run unit & archive-equivalence tests (including 1e-12 match against frozen figure-eight archive)",
        "OPENBLAS_NUM_THREADS=1 PYTHONPATH=$PWD python3 -m pytest test/test_twin_experiment.py -v",
        "",
        "# 2. Regenerate this configuration into a fresh directory, preserving archived evidence",
        'RUN_ROOT="$(mktemp -d)"',
        "OPENBLAS_NUM_THREADS=1 python3 scripts/run_twin_experiment.py \\",
        '  --output-dir "$RUN_ROOT/study" --report-md "$RUN_ROOT/report.md" \\',
        f"  --duration {meta['duration_s']:g} --seeds {' '.join(map(str, meta['seeds']))}",
        "",
        "# 3. Verify frozen 2026-11-22 twin audit archive remains bit-identical at 1e-12",
        "OPENBLAS_NUM_THREADS=1 python3 scripts/reproduce_twin_audit.py \\",
        "  --output-dir /tmp/amr-twin-audit-check --seeds 1201 1202 --verify-archive",
        "```",
        "",
        "## 4. Scope Boundaries & Non-Claims",
        "- **Offline open-loop localization mirror**: Neither `FullTwin` nor `ExcitationGatedTwin` feeds pose back into the closed-loop `Tracker` or `VelocityEKF`; closed-loop slip control requires separate stability verification.",
        "- **Unobservable regimes preserved honestly**: Pure longitudinal slip (`slip_linear_only`), zero-turn straight-aisle slip (`straight_line`), and sudden IMU bias steps (`sensor_gyro_bias_step`) require additional physical sensing (e.g., 2D LiDAR scan matching, visual/wheel-current torque residuals, or dual-IMU redundancy) rather than dead-reckoning heuristics.",
        "",
    ])
    md_path.parent.mkdir(parents=True, exist_ok=True)
    with md_path.open("x", encoding="utf-8") as handle:
        handle.write("\n".join(lines))


def run_study(
    output_dir: Path,
    seeds: List[int],
    duration: float = 30.0,
    report_md: Path = None,
) -> Dict[str, object]:
    if not seeds or any(type(seed) is not int or seed < 0 for seed in seeds) or len(set(seeds)) != len(seeds):
        raise ValueError("Provide unique non-negative integer seeds")
    if not math.isfinite(duration) or duration < 16.0:
        raise ValueError("Duration must be finite and include the full [12, 16) s fault window")
    output_dir = Path(output_dir)
    if output_dir.exists() or output_dir.is_symlink():
        raise FileExistsError("Use a fresh output directory; existing evidence is preserved")
    if report_md is not None:
        report_md = Path(report_md)
        if report_md.exists() or report_md.is_symlink():
            raise FileExistsError("Use a fresh report path; existing evidence is preserved")
        out_resolved, report_resolved = output_dir.resolve(), report_md.resolve()
        if (out_resolved == report_resolved or out_resolved in report_resolved.parents
                or report_resolved in out_resolved.parents):
            raise ValueError("Optional report path must be separate from the output directory")

    frozen_hashes = verify_frozen_archive_hashes(ROOT)
    output_dir.mkdir(parents=True, exist_ok=False)

    all_trials: List[Dict[str, object]] = []
    cell_summaries: List[Dict[str, object]] = []

    for traj in TRAJECTORY_NAMES:
        for reg in REGIME_NAMES:
            cell_rows = []
            for seed in seeds:
                row = run_paired_trial(traj, reg, seed=seed, duration=duration)
                cell_rows.append(row)
                all_trials.append(row)

            ekf_vals = np.array([r["ekf_rmse_m"] for r in cell_rows], dtype=np.float64)
            no_vals = np.array([r["no_traction_twin_rmse_m"] for r in cell_rows], dtype=np.float64)
            full_vals = np.array([r["full_twin_rmse_m"] for r in cell_rows], dtype=np.float64)
            gated_vals = np.array([r["gated_twin_rmse_m"] for r in cell_rows], dtype=np.float64)
            latencies = [r["first_alarm_latency_s"] for r in cell_rows if r["first_alarm_latency_s"] is not None]

            cell_summaries.append({
                "trajectory": traj,
                "regime": reg,
                "v_traction": REGIME_SPECS[reg].v_traction,
                "w_traction": REGIME_SPECS[reg].w_traction,
                "seed_count": len(seeds),
                "mean_abs_wheel_omega_in_window_rad_s": float(np.mean([r["mean_abs_wheel_omega_in_window_rad_s"] for r in cell_rows])),
                "ekf_mean_rmse_m": float(np.mean(ekf_vals)),
                "ekf_std_rmse_m": float(np.std(ekf_vals)),
                "no_traction_mean_rmse_m": float(np.mean(no_vals)),
                "no_traction_std_rmse_m": float(np.std(no_vals)),
                "full_twin_mean_rmse_m": float(np.mean(full_vals)),
                "full_twin_std_rmse_m": float(np.std(full_vals)),
                "gated_twin_mean_rmse_m": float(np.mean(gated_vals)),
                "gated_twin_std_rmse_m": float(np.std(gated_vals)),
                "full_minus_no_traction_ci95": paired_bootstrap_ci(full_vals - no_vals),
                "gated_minus_no_traction_ci95": paired_bootstrap_ci(gated_vals - no_vals),
                "gated_minus_full_ci95": paired_bootstrap_ci(gated_vals - full_vals),
                "gated_minus_ekf_ci95": paired_bootstrap_ci(gated_vals - ekf_vals),
                "mean_alarm_fraction_in_window": float(np.mean([r["alarm_fraction_in_window"] for r in cell_rows])),
                "mean_alarm_fraction_total": float(np.mean([r["alarm_fraction_total"] for r in cell_rows])),
                "detected_seed_count": len(latencies),
                "median_first_alarm_latency_s": float(np.median(latencies)) if latencies else None,
            })

    rep_trace = run_paired_trial("warehouse_stadium", "slip_yaw_only", seed=seeds[0], duration=duration, return_traces=True)
    fig_path = output_dir / "comparison.png"
    generate_comparison_figure(fig_path, cell_summaries, rep_trace)

    csv_path = output_dir / "trials.csv"
    fieldnames = [
        "trajectory", "regime", "seed", "samples", "mean_abs_wheel_omega_in_window_rad_s",
        "ekf_rmse_m", "no_traction_twin_rmse_m", "full_twin_rmse_m", "gated_twin_rmse_m",
        "ekf_end_error_m", "no_traction_twin_end_error_m", "full_twin_end_error_m", "gated_twin_end_error_m",
        "alarm_fraction_total", "alarm_fraction_in_window", "first_alarm_latency_s", "gated_imu_fallback_steps",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames, lineterminator="\n")
        writer.writeheader()
        for row in all_trials:
            writer.writerow({k: row[k] for k in fieldnames})

    verdicts = evaluate_hypotheses(cell_summaries)
    payload: Dict[str, object] = {
        "schema_version": 1,
        "metadata": {
            "scope": "Simulation-only multi-trajectory & multi-fault AMR offline digital twin study.",
            "duration_s": duration,
            "fault_window_s": [12.0, 16.0],
            "trajectories": list(TRAJECTORY_NAMES),
            "regimes": list(REGIME_NAMES),
            "seeds": seeds,
            "trial_count": len(all_trials),
            "estimator_evaluations": len(all_trials) * 4,
            "python": platform.python_version(),
            "numpy": np.__version__,
            "frozen_archive_source_sha256": frozen_hashes,
            "frozen_archive_intact": True,
        },
        "hypothesis_verdicts": verdicts,
        "cell_summaries": cell_summaries,
    }

    summary_path = output_dir / "summary.json"
    summary_path.write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")

    # Write local REPORT.md inside output_dir and optional docs/DIGITAL_TWIN_EXPERIMENT.md
    write_study_markdown(output_dir / "REPORT.md", payload, "comparison.png")
    if report_md is not None:
        rel_fig = os.path.relpath(fig_path, report_md.parent)
        write_study_markdown(report_md, payload, rel_fig)

    manifest = {
        "summary_sha256": _sha256(summary_path),
        "trials_csv_sha256": _sha256(csv_path),
        "comparison_png_sha256": _sha256(fig_path),
        "trial_count": len(all_trials),
        "estimator_evaluations": len(all_trials) * 4,
    }
    (output_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print("STUDY_COMPLETED:", json.dumps({"manifest": manifest, "verdicts": verdicts}, indent=2), flush=True)
    return payload


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--output-dir",
        type=Path,
        required=True,
        help="New directory for run outputs (must not exist)",
    )
    parser.add_argument(
        "--seeds",
        type=int,
        nargs="+",
        default=list(range(2001, 2021)),
    )
    parser.add_argument("--duration", type=float, default=30.0)
    parser.add_argument("--report-md", type=Path, default=None)
    args = parser.parse_args()
    run_study(args.output_dir, args.seeds, duration=args.duration, report_md=args.report_md)


if __name__ == "__main__":
    main()
