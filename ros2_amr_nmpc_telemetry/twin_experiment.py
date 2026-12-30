"""Multi-trajectory & multi-fault offline AMR digital twin experiment module.

Strictly additive: leaves core.py, simulation.py, slip_detector.py, and
digital_twin.py completely unmodified so archived SHA-256 reproduction checks
remain bit-identical. All experiments are simulation-only.
"""

from collections import deque
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from .core import Tracker, VelocityEKF, normalize_angle, reference as figure_eight_reference
from .digital_twin import AMRDigitalTwin
from .simulation import DifferentialDrivePlant, PlantConfig
from .slip_detector import YawRateSlipDetector

FROZEN_ARCHIVE_FILES: Tuple[str, ...] = (
    "ros2_amr_nmpc_telemetry/core.py",
    "ros2_amr_nmpc_telemetry/simulation.py",
    "ros2_amr_nmpc_telemetry/slip_detector.py",
    "ros2_amr_nmpc_telemetry/digital_twin.py",
    "scripts/digital_twin_replay.py",
    "scripts/slip_model_mismatch_check.py",
    "scripts/slip_compensation_experiment.py",
    "scripts/reproduce_twin_audit.py",
)

TRAJECTORY_NAMES: Tuple[str, ...] = (
    "figure_eight",
    "constant_circle",
    "warehouse_stadium",
    "straight_line",
)

REGIME_NAMES: Tuple[str, ...] = (
    "nominal",
    "slip_matched",
    "slip_half_linear",
    "slip_linear_only",
    "slip_yaw_only",
    "sensor_imu_dropout",
    "sensor_gyro_bias_step",
)


def verify_frozen_archive_hashes(repo_root: Path) -> Dict[str, str]:
    """Confirm all 8 archive-locked files match their frozen SHA-256 digests."""
    archive_json = repo_root / "docs/research/twin-audit-2026-11-22/twin_model_mismatch_evidence.json"
    expected_map = json.loads(archive_json.read_text())["source_sha256"]
    observed = {}
    for rel in FROZEN_ARCHIVE_FILES:
        digest = hashlib.sha256((repo_root / rel).read_bytes()).hexdigest()
        observed[rel] = digest
        if rel in expected_map and expected_map[rel] != digest:
            raise ValueError(f"Frozen archive file modified: {rel}")
    return observed


def constant_circle_reference(t: float, radius: float = 2.0, omega: float = 0.30) -> Tuple[float, float, float, float, float]:
    """Constant-curvature circular orbit starting at (0, 0, 0) with v = R*omega = 0.60 m/s."""
    angle = omega * t
    x = radius * math.sin(angle)
    y = radius * (1.0 - math.cos(angle))
    yaw = normalize_angle(angle)
    speed = radius * omega
    return x, y, yaw, speed, omega


def straight_line_reference(t: float, speed: float = 0.60) -> Tuple[float, float, float, float, float]:
    """Zero-curvature straight cruise along +x starting at (0, 0, 0)."""
    return speed * t, 0.0, 0.0, speed, 0.0


def _build_stadium_table(dt_table: float = 0.002, horizon: float = 35.0) -> np.ndarray:
    """Precompute C^1-smooth warehouse corridor-turn trajectory (straight aisles + 90-deg turns).

    Cycle = 5.5 s: 3.0 s straight aisle (v=0.60 m/s, w=0) + 2.5 s 90-deg raised-cosine turn (v=0.50 m/s).
    Across [12.0, 16.0) s, t in [11.0, 14.0) is a straight aisle and t in [14.0, 16.5) is a 90-deg turn,
    exercising delayed straight-line onset followed by immediate corner-turn excitation.
    """
    n = int(math.ceil(horizon / dt_table)) + 2
    table = np.zeros((n, 5), dtype=np.float64)
    x = y = yaw = 0.0
    t_straight = 3.0
    t_turn = 2.5
    cycle = t_straight + t_turn
    for i in range(n):
        t = i * dt_table
        phase = t % cycle
        if phase < t_straight:
            v = 0.60
            w = 0.0
        else:
            s = phase - t_straight
            v = 0.50
            # Integral of (pi / (2 * t_turn)) * (1 - cos(2*pi*s/t_turn)) over [0, t_turn] is exact pi/2.
            w = (math.pi / (2.0 * t_turn)) * (1.0 - math.cos(2.0 * math.pi * s / t_turn))
        table[i] = (x, y, normalize_angle(yaw), v, w)
        x += v * math.cos(yaw + 0.5 * w * dt_table) * dt_table
        y += v * math.sin(yaw + 0.5 * w * dt_table) * dt_table
        yaw = normalize_angle(yaw + w * dt_table)
    return table


_STADIUM_DT = 0.002
_STADIUM_TABLE = _build_stadium_table(_STADIUM_DT, 35.0)


def warehouse_stadium_reference(t: float) -> Tuple[float, float, float, float, float]:
    idx = min(max(int(round(t / _STADIUM_DT)), 0), len(_STADIUM_TABLE) - 1)
    row = _STADIUM_TABLE[idx]
    return float(row[0]), float(row[1]), float(row[2]), float(row[3]), float(row[4])


def get_trajectory_fn(name: str) -> Callable[[float], Tuple[float, float, float, float, float]]:
    if name == "figure_eight":
        return figure_eight_reference
    if name == "constant_circle":
        return constant_circle_reference
    if name == "warehouse_stadium":
        return warehouse_stadium_reference
    if name == "straight_line":
        return straight_line_reference
    raise ValueError(f"Unknown trajectory: {name!r}")


class CustomReferenceTracker:
    """Exact Lyapunov-integral tracking law of core.Tracker parameterized by an arbitrary reference_fn."""

    def __init__(
        self,
        reference_fn: Callable[[float], Tuple[float, float, float, float, float]],
        kx: float = 1.4,
        ky: float = 2.8,
        ktheta: float = 2.0,
        ki_v: float = 0.3,
        integral_limit: float = 0.4,
        v_max: float = 1.5,
        omega_max: float = 2.0,
        accel_max: float = 2.5,
    ):
        self.reference_fn = reference_fn
        self.kx = kx
        self.ky = ky
        self.ktheta = ktheta
        self.ki_v = ki_v
        self.integral_limit = integral_limit
        self.v_max = v_max
        self.omega_max = omega_max
        self.accel_max = accel_max
        self.reset()

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_v = 0.0

    def step(self, pose: Sequence[float], t: float, dt: float) -> Tuple[float, float]:
        if not all(math.isfinite(v) for v in (*pose, t, dt)) or not 1e-5 < dt <= 0.2:
            self.reset()
            return 0.0, 0.0
        xr, yr, theta, vr, wr = self.reference_fn(t)
        x, y, yaw = pose
        dx, dy = xr - x, yr - y
        ex = math.cos(yaw) * dx + math.sin(yaw) * dy
        ey = -math.sin(yaw) * dx + math.cos(yaw) * dy
        et = normalize_angle(theta - yaw)
        self.integral = float(np.clip(self.integral + ex * dt, -self.integral_limit, self.integral_limit))
        raw = vr * math.cos(et) + self.kx * ex + self.ki_v * self.integral
        v = float(np.clip(raw, self.previous_v - self.accel_max * dt, self.previous_v + self.accel_max * dt))
        v = float(np.clip(v, -self.v_max, self.v_max))
        omega = float(np.clip(wr + vr * (self.ky * ey + self.ktheta * math.sin(et)), -self.omega_max, self.omega_max))
        self.previous_v = v
        return v, omega


class NoTractionTwin:
    """Structural baseline: identical bias-corrected gyro heading as AMRDigitalTwin, but unscaled wheel_v."""

    def __init__(self, threshold: float = 0.030, confirm_samples: int = 1):
        self.detector = YawRateSlipDetector(threshold=threshold, confirm_samples=confirm_samples)
        self.reset()

    def reset(self) -> None:
        self.detector.reset()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.bias = 0.0
        self.slip = False
        self.slip_events = 0
        self.slip_time = 0.0
        self._t_prev: Optional[float] = None

    def update(self, t: float, wheel_v: float, wheel_w: float, gyro_w: float) -> Dict[str, object]:
        if not all(math.isfinite(val) for val in (t, wheel_v, wheel_w, gyro_w)):
            return self.telemetry(t, valid=False)
        if self._t_prev is not None and t <= self._t_prev:
            return self.telemetry(t, valid=False)
        was_slipping = self.slip
        self.slip = self.detector.update(wheel_w, gyro_w)
        if self.slip and not was_slipping:
            self.slip_events += 1
        self.bias = -self.detector.center
        if self._t_prev is not None and 0.0 < t - self._t_prev <= 0.5:
            dt = t - self._t_prev
            w = gyro_w - self.bias
            self.x += wheel_v * math.cos(self.yaw + 0.5 * w * dt) * dt
            self.y += wheel_v * math.sin(self.yaw + 0.5 * w * dt) * dt
            self.yaw = normalize_angle(self.yaw + w * dt)
            if self.slip:
                self.slip_time += dt
        self._t_prev = t
        return self.telemetry(t, valid=True)

    def telemetry(self, t: float, valid: bool = True) -> Dict[str, object]:
        return {
            "t": t,
            "valid": valid,
            "x": self.x,
            "y": self.y,
            "yaw": self.yaw,
            "traction": 1.0,
            "gyro_bias": self.bias,
            "slip": self.slip,
            "residual_score": self.detector.score,
            "slip_events": self.slip_events,
            "slip_time": self.slip_time,
        }


class ExcitationGatedTwin:
    """Rotational-SNR shrinkage digital twin with explicit wheel-yaw fallback on IMU dropout.

    During a yaw-residual slip alarm, raw yaw traction s_yaw is shrunk toward 1.0 by:
      1) Rotational excitation weight w_rot = P_omega / (P_omega + gate_omega_ref**2), where
         P_omega is the mean squared wheel yaw rate over the estimation window.
      2) Conservative linear-yaw coupling shrinkage kappa in [0, 1]:
         s_eff = 1.0 - kappa * w_rot * (1.0 - s_yaw).

    When gyro_w is non-finite (IMU packet dropout) while t, wheel_v, wheel_w remain finite and
    strictly increasing, pose integrates via wheel odometry (w = wheel_w, imu_fallback=True)
    so neither pose propagation nor timestamp continuity freezes across transient IMU outages.
    """

    def __init__(
        self,
        threshold: float = 0.030,
        confirm_samples: int = 1,
        window: int = 50,
        encoder_std: float = 0.03,
        s_min: float = 0.3,
        coupling_shrinkage: float = 0.55,
        gate_omega_ref: float = 0.25,
    ):
        if int(window) != window or window < 1:
            raise ValueError("window must be a positive integer")
        if not (math.isfinite(encoder_std) and encoder_std > 0):
            raise ValueError("encoder_std must be finite and positive")
        if not (math.isfinite(s_min) and 0 < s_min <= 1):
            raise ValueError("s_min must be in (0, 1]")
        if not (math.isfinite(coupling_shrinkage) and 0.0 <= coupling_shrinkage <= 1.0):
            raise ValueError("coupling_shrinkage must be in [0, 1]")
        if not (math.isfinite(gate_omega_ref) and gate_omega_ref > 0):
            raise ValueError("gate_omega_ref must be finite and positive")

        self.detector = YawRateSlipDetector(threshold=threshold, confirm_samples=confirm_samples)
        self.window = int(window)
        self.prior = self.window * (encoder_std ** 2)
        self.s_min = float(s_min)
        self.coupling_shrinkage = float(coupling_shrinkage)
        self.gate_power_ref = float(gate_omega_ref ** 2)
        self._cross: deque = deque(maxlen=self.window)
        self._power: deque = deque(maxlen=self.window)
        self.reset()

    def reset(self) -> None:
        self.detector.reset()
        self._cross.clear()
        self._power.clear()
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.raw_yaw_traction = 1.0
        self.excitation_weight = 0.0
        self.traction = 1.0
        self.bias = 0.0
        self.slip = False
        self.imu_fallback = False
        self.imu_fallback_steps = 0
        self.slip_events = 0
        self.slip_time = 0.0
        self._t_prev: Optional[float] = None

    def update(self, t: float, wheel_v: float, wheel_w: float, gyro_w: float) -> Dict[str, object]:
        if not all(math.isfinite(val) for val in (t, wheel_v, wheel_w)):
            return self.telemetry(t, valid=False)
        if self._t_prev is not None and t <= self._t_prev:
            return self.telemetry(t, valid=False)

        if not math.isfinite(gyro_w):
            # IMU-only packet loss: integrate wheel dead-reckoning without mutating slip detector baseline.
            self.imu_fallback = True
            self.imu_fallback_steps += 1
            self.traction = 1.0
            if self._t_prev is not None and 0.0 < t - self._t_prev <= 0.5:
                dt = t - self._t_prev
                self.x += wheel_v * math.cos(self.yaw + 0.5 * wheel_w * dt) * dt
                self.y += wheel_v * math.sin(self.yaw + 0.5 * wheel_w * dt) * dt
                self.yaw = normalize_angle(self.yaw + wheel_w * dt)
            self._t_prev = t
            return self.telemetry(t, valid=True)

        self.imu_fallback = False
        was_slipping = self.slip
        self.slip = self.detector.update(wheel_w, gyro_w)
        if self.slip and not was_slipping:
            self.slip_events += 1
        self.bias = -self.detector.center
        self._cross.append(wheel_w * (gyro_w + self.detector.center))
        self._power.append(wheel_w * wheel_w)

        mean_rot_power = (sum(self._power) / len(self._power)) if self._power else 0.0
        self.excitation_weight = float(mean_rot_power / (mean_rot_power + self.gate_power_ref))

        if self.slip:
            s_raw = (sum(self._cross) + self.prior) / (sum(self._power) + self.prior)
            self.raw_yaw_traction = float(min(1.0, max(self.s_min, s_raw)))
            eff_gain = self.coupling_shrinkage * self.excitation_weight
            self.traction = float(1.0 - eff_gain * (1.0 - self.raw_yaw_traction))
        else:
            self.raw_yaw_traction = 1.0
            self.traction = 1.0

        if self._t_prev is not None and 0.0 < t - self._t_prev <= 0.5:
            dt = t - self._t_prev
            v = self.traction * wheel_v
            w = gyro_w - self.bias
            self.x += v * math.cos(self.yaw + 0.5 * w * dt) * dt
            self.y += v * math.sin(self.yaw + 0.5 * w * dt) * dt
            self.yaw = normalize_angle(self.yaw + w * dt)
            if self.slip:
                self.slip_time += dt
        self._t_prev = t
        return self.telemetry(t, valid=True)

    def telemetry(self, t: float, valid: bool = True) -> Dict[str, object]:
        return {
            "t": t,
            "valid": valid,
            "x": self.x,
            "y": self.y,
            "yaw": self.yaw,
            "traction": self.traction,
            "raw_yaw_traction": self.raw_yaw_traction,
            "excitation_weight": self.excitation_weight,
            "imu_fallback": self.imu_fallback,
            "imu_fallback_steps": self.imu_fallback_steps,
            "gyro_bias": self.bias,
            "slip": self.slip,
            "residual_score": self.detector.score,
            "slip_events": self.slip_events,
            "slip_time": self.slip_time,
        }


@dataclass(frozen=True)
class RegimeSpec:
    name: str
    v_traction: float
    w_traction: float
    imu_dropout: bool = False
    gyro_bias_step_rad_s: float = 0.0


REGIME_SPECS: Dict[str, RegimeSpec] = {
    "nominal": RegimeSpec("nominal", 1.0, 1.0),
    "slip_matched": RegimeSpec("slip_matched", 0.65, 0.65),
    "slip_half_linear": RegimeSpec("slip_half_linear", 0.825, 0.65),
    "slip_linear_only": RegimeSpec("slip_linear_only", 0.65, 1.00),
    "slip_yaw_only": RegimeSpec("slip_yaw_only", 1.00, 0.65),
    "sensor_imu_dropout": RegimeSpec("sensor_imu_dropout", 1.0, 1.0, imu_dropout=True),
    "sensor_gyro_bias_step": RegimeSpec("sensor_gyro_bias_step", 1.0, 1.0, gyro_bias_step_rad_s=0.035),
}


def _step_plant_asymmetric(plant: DifferentialDrivePlant, t: float, dt: float, v_scale: float, w_scale: float) -> None:
    """Advance plant by one dt with separate linear/yaw traction scales without monkeypatching simulation.py."""
    c = plant.config
    age = t - plant.last_command
    plant.watchdog = not 0.0 <= age < c.command_timeout
    target = np.zeros(2) if plant.watchdog else plant.target
    delta = (target - plant.wheels) * (1.0 - math.exp(-dt / c.motor_time_constant))
    plant.wheels += np.clip(delta, -c.wheel_accel_limit * dt, c.wheel_accel_limit * dt)
    plant.wheel_position += plant.wheels * dt
    left, right = plant.wheels * c.wheel_radius
    v = v_scale * (left + right) / 2.0
    w = w_scale * (right - left) / c.wheel_separation
    plant.pose[0] += v * math.cos(plant.pose[2] + 0.5 * w * dt) * dt
    plant.pose[1] += v * math.sin(plant.pose[2] + 0.5 * w * dt) * dt
    plant.pose[2] = normalize_angle(plant.pose[2] + w * dt)
    plant.velocity[:] = v, w


def run_paired_trial(
    trajectory: str,
    regime: str,
    seed: int,
    duration: float = 30.0,
    fault_window: Tuple[float, float] = (12.0, 16.0),
    plant_config: Optional[PlantConfig] = None,
    return_traces: bool = False,
) -> Dict[str, object]:
    """Run one seeded closed-loop trial and score all four estimators on identical sensor timestamps."""
    ref_fn = get_trajectory_fn(trajectory)
    spec = REGIME_SPECS[regime]
    tracker = Tracker(ki_v=0.3) if trajectory == "figure_eight" else CustomReferenceTracker(ref_fn, ki_v=0.3)
    plant = DifferentialDrivePlant(seed=seed, config=plant_config)
    ekf = VelocityEKF(estimate_gyro_bias=True)
    no_traction_twin = NoTractionTwin()
    full_twin = AMRDigitalTwin()
    gated_twin = ExcitationGatedTwin()

    dt = 0.01
    f_start, f_end = fault_window
    last_odom = last_imu = -math.inf
    filtered_stamp = -math.inf

    truth_xy = []
    # Optional offline streams for sensor replay. Never pass truth to the controller.
    wheel_forward, body_forward, signed_progress = [], [], []
    progress_m = 0.0
    ekf_xy = []
    no_tr_xy = []
    full_xy = []
    gated_xy = []
    sensor_times = []
    wheel_omegas_in_fault = []
    full_alarms = []
    gated_alarms = []

    for k in range(int(round(duration / dt))):
        t = k * dt
        in_fault = f_start <= t < f_end
        bias_step_active = (spec.gyro_bias_step_rad_s != 0.0) and (t >= f_start)

        if k % 2 == 0:
            # Capture true pose at exact sensor acquisition timestamp (matching digital_twin_replay.py).
            true_now = (float(plant.pose[0]), float(plant.pose[1]))
            ekf_now = (0.0, 0.0) if k == 0 else (float(ekf.x[0, 0]), float(ekf.x[1, 0]))

            wheel, imu_raw = plant.sensors()
            if return_traces:
                wheel_forward.append(float(wheel[0]))
                body_forward.append(float(plant.velocity[0]))
                signed_progress.append(progress_m)
            imu_obs = float(imu_raw) + (spec.gyro_bias_step_rad_s if bias_step_active else 0.0)
            if spec.imu_dropout and in_fault:
                imu_obs = math.nan

            # Update EKF
            if math.isfinite(imu_obs) and ekf.update_imu(imu_obs):
                last_imu = t
            if ekf.update(wheel, (3, 4), ekf.R_odom):
                last_odom = t

            # Update three offline mirrors with identical sensor packet
            out_no = no_traction_twin.update(t, float(wheel[0]), float(wheel[1]), imu_obs)
            out_full = full_twin.update(t, float(wheel[0]), float(wheel[1]), imu_obs)
            out_gated = gated_twin.update(t, float(wheel[0]), float(wheel[1]), imu_obs)

            sensor_times.append(t)
            truth_xy.append(true_now)
            ekf_xy.append(ekf_now)
            no_tr_xy.append((float(out_no["x"]), float(out_no["y"])))
            full_xy.append((float(out_full["x"]), float(out_full["y"])))
            gated_xy.append((float(out_gated["x"]), float(out_gated["y"])))
            full_alarms.append(bool(out_full["slip"]))
            gated_alarms.append(bool(out_gated["slip"]))
            if in_fault:
                wheel_omegas_in_fault.append(abs(float(wheel[1])))

        # Closed-loop controller & plant advance. For sensor_imu_dropout, keep controller active on
        # wheel odometry so estimators are evaluated on a moving robot rather than a parked chassis.
        imu_fresh = (t - last_imu < 0.5) or (spec.imu_dropout and (t - last_odom < 0.5))
        if (t - last_odom < 0.5) and imu_fresh:
            ekf.predict(dt)
            if k % 2 == 0:
                filtered_stamp = t
        if t - filtered_stamp < 0.5:
            cmd = tracker.step(ekf.x[:3, 0], t, dt)
        else:
            tracker.reset()
            cmd = (0.0, 0.0)
        plant.command(*cmd, t)

        v_scale = spec.v_traction if in_fault else 1.0
        w_scale = spec.w_traction if in_fault else 1.0
        _step_plant_asymmetric(plant, t, dt, v_scale, w_scale)
        if return_traces:
            progress_m += float(plant.velocity[0]) * dt

    truth_arr = np.asarray(truth_xy, dtype=np.float64)
    t_arr = np.asarray(sensor_times, dtype=np.float64)
    in_window_mask = (t_arr >= f_start) & (t_arr < f_end)

    def _rmse(est_list: List[Tuple[float, float]]) -> float:
        arr = np.asarray(est_list, dtype=np.float64)
        return float(np.sqrt(np.mean(np.sum((arr - truth_arr) ** 2, axis=1))))

    def _end_err(est_list: List[Tuple[float, float]]) -> float:
        arr = np.asarray(est_list, dtype=np.float64)
        return float(np.linalg.norm(arr[-1] - truth_arr[-1]))

    full_alarm_arr = np.asarray(full_alarms, dtype=bool)
    first_in_window = np.flatnonzero(full_alarm_arr & in_window_mask)
    first_latency = float(t_arr[first_in_window[0]] - f_start) if len(first_in_window) else None

    result: Dict[str, object] = {
        "trajectory": trajectory,
        "regime": regime,
        "seed": int(seed),
        "samples": len(sensor_times),
        "mean_abs_wheel_omega_in_window_rad_s": float(np.mean(wheel_omegas_in_fault)) if wheel_omegas_in_fault else 0.0,
        "ekf_rmse_m": _rmse(ekf_xy),
        "no_traction_twin_rmse_m": _rmse(no_tr_xy),
        "full_twin_rmse_m": _rmse(full_xy),
        "gated_twin_rmse_m": _rmse(gated_xy),
        "ekf_end_error_m": _end_err(ekf_xy),
        "no_traction_twin_end_error_m": _end_err(no_tr_xy),
        "full_twin_end_error_m": _end_err(full_xy),
        "gated_twin_end_error_m": _end_err(gated_xy),
        "alarm_fraction_total": float(np.mean(full_alarm_arr)),
        "alarm_fraction_in_window": float(np.mean(full_alarm_arr[in_window_mask])) if np.any(in_window_mask) else 0.0,
        "first_alarm_latency_s": first_latency,
        "gated_imu_fallback_steps": int(gated_twin.imu_fallback_steps),
    }
    if return_traces:
        result["traces"] = {
            "t": t_arr,
            "truth": truth_arr,
            "wheel_v_m_s": np.asarray(wheel_forward, dtype=np.float64),
            "body_v_m_s": np.asarray(body_forward, dtype=np.float64),
            "signed_progress_m": np.asarray(signed_progress, dtype=np.float64),
            "ekf": np.asarray(ekf_xy, dtype=np.float64),
            "no_traction": np.asarray(no_tr_xy, dtype=np.float64),
            "full_twin": np.asarray(full_xy, dtype=np.float64),
            "gated_twin": np.asarray(gated_xy, dtype=np.float64),
        }
    return result


def paired_bootstrap_ci(
    diffs: Sequence[float],
    n_boot: int = 10000,
    alpha: float = 0.05,
    rng_seed: int = 20261213,
) -> Dict[str, float]:
    """Deterministic nonparametric paired bootstrap 95% confidence interval for mean(diffs)."""
    arr = np.asarray(diffs, dtype=np.float64)
    n = len(arr)
    if n == 0:
        raise ValueError("diffs must be non-empty")
    rng = np.random.default_rng(rng_seed)
    idx = rng.integers(0, n, size=(n_boot, n))
    means = np.mean(arr[idx], axis=1)
    lo = float(np.quantile(means, alpha / 2.0))
    hi = float(np.quantile(means, 1.0 - alpha / 2.0))
    return {
        "mean": float(np.mean(arr)),
        "std": float(np.std(arr)),
        "ci95_low": lo,
        "ci95_high": hi,
        "n_negative": int(np.sum(arr < -1e-12)),
        "n_positive": int(np.sum(arr > 1e-12)),
        "n_tie": int(np.sum(np.abs(arr) <= 1e-12)),
    }
