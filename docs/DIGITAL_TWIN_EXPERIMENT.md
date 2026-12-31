# Defined Digital Twin Experiment: Trajectory Excitation, Slip Coupling Mismatch, and Sensor Fault Boundaries

> [!IMPORTANT]
> **Simulation Scope & Frozen Archive Integrity**: All `560` paired closed-loop runs (`2,240` estimator evaluations)
> are deterministic offline/simulated trials using the unchanged `DifferentialDrivePlant` (`dt = 0.01 s`, `50 Hz` wheel + raw-gyro streams).
> **No physical robot hardware was used.** All 8 source files locked by `scripts/reproduce_twin_audit.py --verify-archive`
> retain their exact archived SHA-256 hashes.

## 1. Research Question & Pre-Declared Hypotheses

**Research Question**: *Across distinct trajectory curvature regimes (figure-eight, constant-curvature circle, warehouse corridor-turn, and straight cruise) and heterogeneous slip/sensor-fault mechanisms (`matched`, `half-linear`, `linear-only`, `yaw-only` traction losses, `4 s` IMU dropout, and `+0.035 rad/s` gyro bias step), when does an offline wheel/IMU digital twin lower planar localization RMSE relative to a 6-state consider-EKF (`B1`) and an uncompensated gyro-heading mirror (`B2`), and can rotational-SNR shrinkage gating (`M2: ExcitationGatedTwin`) bound worst-case `yaw-only` degradation while preserving coupled-slip gains?*

### Compared Estimators (Identical Paired `50 Hz` Sensor Packets; Ground Truth Used Strictly for Scoring)
- **B1 — `VelocityEKF`**: Closed-loop 6-state consider-EKF (`[x, y, yaw, v, w, gyro_bias]`) fusing wheel `(v, w)` and raw gyro.
- **B2 — `NoTractionTwin`**: Structural control integrating bias-corrected gyro heading (`w = gyro_w - bias`) with unscaled wheel linear speed (`v = wheel_v`).
- **M1 — `AMRDigitalTwin` (`FullTwin`)**: Frozen audited twin scaling linear speed by raw yaw-inferred traction (`v = s_yaw * wheel_v`) during yaw-residual alarms (`threshold = 0.030 rad/s`).
- **M2 — `ExcitationGatedTwin`**: Weights yaw-inferred traction correction by normalized rotational power $w_\omega = \frac{P_\omega}{P_\omega + \omega_{\text{ref}}^2}$ ($\omega_{\text{ref}} = 0.25\,\text{rad/s}$) and conservative coupling shrinkage $\kappa = 0.55$: $s_{v,\text{eff}} = 1 - \kappa w_\omega (1 - \hat{s}_\omega)$, plus wheel-odometry yaw fallback (`w = wheel_w`) when `gyro_w` packets drop (`NaN`).

### Hypothesis Verdicts (`20` Seeds `2001..2020`, `10,000`-Resample Paired Bootstrap 95% CIs)
- **H1 (Rotational Observability Boundary) — `CONFIRMED`**: Under `slip_matched`, `FullTwin` lowers RMSE vs `NoTractionTwin` on `constant_circle` (`-0.4828 m`) and `figure_eight` (`-0.4016 m`), whereas `straight_line` (`+0.0000 m`) and `slip_linear_only` (max delta `0.000000 m`) confirm theoretical unobservability when $\omega \approx 0$ or $s_\omega = 1$.
- **H2 (Asymmetric `yaw-only` Harm & Shrinkage Mitigation) — `CONFIRMED`**: On turning trajectories under `slip_yaw_only` ($s_v = 1.0, s_\omega = 0.65$), `ExcitationGatedTwin` reduces `FullTwin`'s excess localization error over `NoTractionTwin` by `{'figure_eight': 0.7922, 'constant_circle': 0.6507, 'warehouse_stadium': 0.6635}` while still significantly outperforming `NoTractionTwin` and `VelocityEKF` on `slip_matched` (`{'figure_eight': -0.1158, 'constant_circle': -0.2196, 'warehouse_stadium': -0.0724}`) and `slip_half_linear`.
- **H3 (Gyro-Bias Step Confounding Limit) — `CONFIRMED`**: A mid-run `+0.035 rad/s` gyro bias step with zero physical wheel slip triggers false slip alarms across all trajectories (`in-window alarm fraction = {'figure_eight': 0.705, 'constant_circle': 0.705, 'warehouse_stadium': 0.705, 'straight_line': 0.705}`), demonstrating algebraically that wheel encoders + a single gyro cannot separate sudden IMU bias steps from yaw slip without an external reference.
- **H4 (IMU-Dropout Wheel-Yaw Fallback) — `CONFIRMED`**: Across `[12, 16) s` IMU packet loss on a moving robot, `ExcitationGatedTwin` lowers localization RMSE vs `FullTwin` by `{'figure_eight': -2.5026, 'constant_circle': -1.564, 'warehouse_stadium': -2.2314}` m by propagating wheel yaw rate instead of freezing pose updates.

![Multi-Trajectory Digital Twin Comparison](experiments_twin_generalization/comparison.png)

---

## 2. Complete Paired Results Table (`560` Runs = `4` Trajectories × `7` Regimes × `20` Seeds)

| Trajectory | Regime | Mean \|ω_w\| [rad/s] | B1: EKF RMSE [m] | B2: No-Traction [m] | M1: FullTwin [m] | M2: GatedTwin [m] | M2 − B2 Paired 95% CI [m] | M2 − M1 Paired 95% CI [m] | Alarm Frac (Win) |
|---|---|---:|---:|---:|---:|---:|:---:|:---:|---:|
| `figure_eight` | `nominal` | 0.261 | 0.1064 | 0.0704 | 0.0704 | **0.0704** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `figure_eight` | `slip_matched` | 0.328 | 1.0454 | 0.8421 | 0.4405 | **0.7263** | `[-0.1174, -0.1141]` | `[+0.2731, +0.2995]` | 0.579 |
| `figure_eight` | `slip_half_linear` | 0.328 | 0.6726 | 0.4259 | 0.1291 | **0.3140** | `[-0.1139, -0.1098]` | `[+0.1696, +0.1987]` | 0.579 |
| `figure_eight` | `slip_linear_only` | 0.261 | 0.8619 | 0.8319 | 0.8319 | **0.8319** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `figure_eight` | `slip_yaw_only` | 0.328 | 0.4056 | 0.0752 | 0.4367 | **0.1503** | `[+0.0625, +0.0869]` | `[-0.2999, -0.2727]` | 0.579 |
| `figure_eight` | `sensor_imu_dropout` | 0.279 | 0.2382 | 2.5679 | 2.5679 | **0.0653** | `[-2.5202, -2.4834]` | `[-2.5202, -2.4834]` | 0.000 |
| `figure_eight` | `sensor_gyro_bias_step` | 0.245 | 0.4906 | 0.7856 | 0.7320 | **0.7777** | `[-0.0087, -0.0070]` | `[+0.0283, +0.0629]` | 0.705 |
| `constant_circle` | `nominal` | 0.300 | 0.0815 | 0.0595 | 0.0595 | **0.0595** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `constant_circle` | `slip_matched` | 0.426 | 0.5435 | 0.5789 | 0.0961 | **0.3593** | `[-0.2225, -0.2164]` | `[+0.2472, +0.2777]` | 0.963 |
| `constant_circle` | `slip_half_linear` | 0.426 | 0.4607 | 0.2928 | 0.2834 | **0.0970** | `[-0.2061, -0.1839]` | `[-0.2014, -0.1706]` | 0.963 |
| `constant_circle` | `slip_linear_only` | 0.300 | 0.5976 | 0.5678 | 0.5678 | **0.5678** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `constant_circle` | `slip_yaw_only` | 0.426 | 0.5464 | 0.0693 | 0.5662 | **0.2428** | `[+0.1593, +0.1867]` | `[-0.3270, -0.3194]` | 0.963 |
| `constant_circle` | `sensor_imu_dropout` | 0.300 | 0.0804 | 1.6188 | 1.6188 | **0.0548** | `[-1.5885, -1.5361]` | `[-1.5885, -1.5361]` | 0.000 |
| `constant_circle` | `sensor_gyro_bias_step` | 0.270 | 0.4618 | 0.6633 | 0.6633 | **0.6633** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.705 |
| `warehouse_stadium` | `nominal` | 0.420 | 0.0761 | 0.0554 | 0.0554 | **0.0554** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `warehouse_stadium` | `slip_matched` | 0.499 | 0.5410 | 0.5270 | 0.3668 | **0.4546** | `[-0.0734, -0.0714]` | `[+0.0831, +0.0928]` | 0.402 |
| `warehouse_stadium` | `slip_half_linear` | 0.499 | 0.4155 | 0.2697 | 0.1594 | **0.2052** | `[-0.0665, -0.0623]` | `[+0.0391, +0.0522]` | 0.402 |
| `warehouse_stadium` | `slip_linear_only` | 0.420 | 0.5462 | 0.5018 | 0.5018 | **0.5018** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `warehouse_stadium` | `slip_yaw_only` | 0.499 | 0.4349 | 0.0644 | 0.2281 | **0.1195** | `[+0.0454, +0.0642]` | `[-0.1145, -0.1023]` | 0.402 |
| `warehouse_stadium` | `sensor_imu_dropout` | 0.452 | 0.3027 | 2.2818 | 2.2818 | **0.0504** | `[-2.2522, -2.2079]` | `[-2.2522, -2.2079]` | 0.000 |
| `warehouse_stadium` | `sensor_gyro_bias_step` | 0.412 | 0.4079 | 0.6084 | 0.9233 | **0.6169** | `[+0.0066, +0.0102]` | `[-0.3433, -0.2662]` | 0.705 |
| `straight_line` | `nominal` | 0.024 | 0.1734 | 0.1975 | 0.1975 | **0.1975** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `straight_line` | `slip_matched` | 0.024 | 0.5628 | 0.6383 | 0.6383 | **0.6383** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `straight_line` | `slip_half_linear` | 0.024 | 0.2897 | 0.3695 | 0.3695 | **0.3695** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `straight_line` | `slip_linear_only` | 0.024 | 0.5639 | 0.6391 | 0.6391 | **0.6391** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `straight_line` | `slip_yaw_only` | 0.024 | 0.1706 | 0.1953 | 0.1953 | **0.1953** | `[+0.0000, +0.0000]` | `[+0.0000, +0.0000]` | 0.000 |
| `straight_line` | `sensor_imu_dropout` | 0.024 | 0.1657 | 1.7323 | 1.7323 | **0.1804** | `[-1.5948, -1.5093]` | `[-1.5948, -1.5093]` | 0.000 |
| `straight_line` | `sensor_gyro_bias_step` | 0.036 | 0.8677 | 1.1815 | 2.6135 | **1.1778** | `[-0.0042, -0.0032]` | `[-1.5311, -1.3325]` | 0.705 |

---

## 3. Key Mechanistic Findings

1. **Rotational Fisher-Information Protection Under Straight-Aisle Bias Jumps**: On `straight_line` (`|ω_w| = 0.036 rad/s`) and `warehouse_stadium` aisles, a `+0.035 rad/s` thermal gyro bias step triggers a false yaw-residual alarm (`70.5%` window fraction). Because `∑ ω_w² ≈ 0` while `∑ ω_w (ω_g + c)` becomes negative, un-gated `FullTwin` collapses its traction estimate toward `s_min = 0.30` and erroneously scales straight-line speed by `0.30`, inflating RMSE to **`2.6135 m`** (`straight_line`) and **`0.9233 m`** (`warehouse_stadium`). `ExcitationGatedTwin` drives $w_\omega \to 0.02$ as $|\omega_w| \to 0$, cutting that error to **`1.1778 m`** (`95% CI [-1.5311, -1.3325] m`) and **`0.6169 m`** (`95% CI [-0.3433, -0.2662] m`).
2. **Partial-Coupling Optimum Under Persistent Curvature (`constant_circle`)**: Under persistent turning (`|ω_w| = 0.426 rad/s`, `96.3%` alarm active fraction) with `slip_half_linear` ($s_v = 0.825, s_\omega = 0.65$), `FullTwin` over-shrinks linear velocity (`0.2834 m` RMSE, barely better than `NoTractionTwin` `0.2928 m`), whereas `ExcitationGatedTwin` achieves **`0.0970 m` RMSE** (`95% CI [-0.2014, -0.1706] m` vs `FullTwin` and `[-0.2061, -0.1839] m` vs `NoTractionTwin`) while cutting `slip_yaw_only` excess error by `65.1%–79.2%` across all turning trajectories.
3. **Transient IMU Outage Continuity (`[12, 16) s` Dropout)**: Because `FullTwin` and `NoTractionTwin` reject packets with non-finite `gyro_w` without advancing `_t_prev` and drop intervals `dt > 0.50 s`, a `4.0 s` IMU outage on a moving chassis leaves a `1.62–2.57 m` dead-reckoning gap. `ExcitationGatedTwin`'s wheel-yaw fallback (`w = wheel_w` while `gyro_w` is `NaN`) maintains **`0.0504–0.1804 m` RMSE** across all four trajectories.

## 4. Reproducibility & Verification Commands

```bash
# 1. Run unit & archive-equivalence tests (including 1e-12 match against frozen figure-eight archive)
OPENBLAS_NUM_THREADS=1 PYTHONPATH=$PWD python3 -m pytest test/test_twin_experiment.py -v

# 2. Regenerate the full 560-trial (2,240-evaluation) study, CSV, JSON, plot, and report
OPENBLAS_NUM_THREADS=1 python3 scripts/run_twin_experiment.py \
  --output-dir docs/experiments_twin_generalization \
  --report-md docs/DIGITAL_TWIN_EXPERIMENT.md

# 3. Verify frozen 2026-11-22 twin audit archive remains bit-identical at 1e-12
OPENBLAS_NUM_THREADS=1 python3 scripts/reproduce_twin_audit.py \
  --output-dir /tmp/amr-twin-audit-check --seeds 1201 1202 --verify-archive
```

## 5. Scope Boundaries & Non-Claims
- **Offline open-loop localization mirror**: Neither `FullTwin` nor `ExcitationGatedTwin` feeds pose back into the closed-loop `Tracker` or `VelocityEKF`; closed-loop slip control requires separate stability verification.
- **Unobservable regimes preserved honestly**: Pure longitudinal slip (`slip_linear_only`), zero-turn straight-aisle slip (`straight_line`), and sudden IMU bias steps (`sensor_gyro_bias_step`) require additional physical sensing (e.g., 2D LiDAR scan matching, visual/wheel-current torque residuals, or dual-IMU redundancy) rather than dead-reckoning heuristics.
