"""Causal, offline signed-progress estimates for a 50 Hz differential-drive replay.

The estimator only sees the encoder samples and a stream of synthetic measurements.
Each available cue contributes at most once, on delivery. Past outputs stay frozen.
"""
from dataclasses import dataclass

import numpy as np

DT = 0.02
CALIBRATION_TICKS = 250
MIN_CALIBRATION = 100
METHODS = ('wheel', 'arrival', 'aligned', 'calibrated')


@dataclass(frozen=True)
class Replay:
    progress_m: dict
    received: int
    pending: int
    missing: int
    calibration_n: int
    bias_estimate: float | None


def _vector(data):
    values = np.asarray(data, dtype=np.float64)
    if values.ndim != 1 or not len(values) or not np.isfinite(values).all():
        raise ValueError('Expected a nonempty finite 1-D stream')
    return values


def estimate(wheel_v, cue_v, observed, lag_ticks):
    """Score tick j's velocity increment on arrival j + lag_ticks.

    Tick 0 is the origin and has no distance increment. It contributes no cue.
    The calibrated method uses wheels until 250 ticks of acquisition have
    elapsed. If fewer than 100 calibration pairs arrive, it stays on wheels.
    """
    wheel, cue = _vector(wheel_v), _vector(cue_v)
    mask = np.asarray(observed)
    if mask.dtype.kind != 'b' or mask.shape != wheel.shape or cue.shape != wheel.shape:
        raise ValueError('Equal lengths and a boolean capture mask are required')
    if type(lag_ticks) is not int or lag_ticks < 0:
        raise ValueError('Delay must be a nonnegative integer tick count')

    n = len(wheel)
    valid = np.flatnonzero(mask[1:]) + 1
    j = valid[valid < n - lag_ticks]
    i = j + lag_ticks if len(j) else j
    residual = cue[j] - wheel[j]
    early = j <= CALIBRATION_TICKS
    count = int(early.sum())
    bias = float(residual[early].mean()) if count >= MIN_CALIBRATION else None
    # With constant delay, all calibration observations precede any application.
    increments = wheel.copy()
    increments[0] = 0.0
    estimates = {'wheel': np.cumsum(increments) * DT}
    for name, correction in (
        ('arrival', cue[j] - wheel[i]),
        ('aligned', residual),
        ('calibrated', np.where(early, 0.0, residual - bias)
         if bias is not None else np.zeros_like(residual)),
    ):
        adjusted = increments.copy()
        adjusted[i] += correction
        estimates[name] = np.cumsum(adjusted) * DT
    return Replay(estimates, len(j), len(valid) - len(j), n - 1 - len(valid), count, bias)


def synthetic_inputs(t, body_v, seed):
    """Only this synthetic sensor and the scorer may use simulator ground truth."""
    time, v = _vector(t), _vector(body_v)
    if time.shape != v.shape or not np.allclose(time, np.arange(len(v))*DT, rtol=0, atol=1e-10):
        raise ValueError('Expected an uninterrupted 50 Hz stream from zero')
    noise, loss = [np.random.default_rng(s) for s in np.random.SeedSequence(
        [seed, 73017]).spawn(2)]
    return v + noise.normal(0.0, 0.02, len(v)), {
        'complete': np.ones(len(v), dtype=bool),
        'random20': loss.random(len(v)) >= 0.20,
        # Match the velocity of the preceding plant step, after the fault is set.
        'outage': ~((time > 12.0) & (time <= 16.0)),
    }


def trial_rows(regime, seed, trace):
    """One row per fault, seed, latency, availability and bias condition."""
    t = _vector(trace['t'])
    truth = _vector(trace['signed_progress_m'])
    cue, masks = synthetic_inputs(t, trace['body_v_m_s'], seed)
    if len(t) != 1500 or truth.shape != t.shape:
        raise ValueError('This study requires 1,500 samples')
    for bias in (0.0, 0.04):
        for loss, mask in masks.items():
            for delay in (0, 10, 30):
                r = estimate(trace['wheel_v_m_s'], cue + bias, mask, delay)
                row = dict(regime=regime, seed=seed, bias_m_s=bias, loss=loss,
                           delay_ms=delay*20, received=r.received, pending=r.pending,
                           missing=r.missing, calibration_n=r.calibration_n,
                           estimated_bias_m_s=r.bias_estimate)
                for name in METHODS:
                    error = r.progress_m[name] - truth
                    row[name+'_rmse_m'] = float(np.sqrt(np.mean(error**2)))
                    row[name+'_end_m'] = float(error[-1])
                yield row
