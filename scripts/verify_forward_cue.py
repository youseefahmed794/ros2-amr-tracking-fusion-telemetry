#!/usr/bin/env python3
"""Independent event-loop check for pairs.csv. Shares the plant, not the estimator."""
from collections import Counter
import csv
from itertools import product
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from ros2_amr_nmpc_telemetry.twin_experiment import run_paired_trial  # noqa: E402

MODES = ('nominal', 'slip_linear_only', 'slip_yaw_only', 'slip_matched')
METHODS = ('wheel', 'arrival', 'aligned', 'calibrated')


def read_grid(path):
    with path.open(encoding='utf-8', newline='') as stream:
        rows = list(csv.DictReader(stream))
    pairs = {}
    for row in rows:
        key = (row['regime'], int(row['seed']), float(row['bias_m_s']),
               row['loss'], int(row['delay_ms']))
        if key in pairs:
            raise ValueError(f'Duplicate key {key}')
        pairs[key] = row
    expected = set(product(MODES, range(41001, 41021), (0., .04),
                           ('complete', 'random20', 'outage'), (0, 200, 600)))
    if set(pairs) != expected:
        raise ValueError('Study grid differs from the fixed design')
    return pairs


def reference(trace, seed, bias, loss, delay):
    # Scalar, one arrival per tick. Independent generation from the declared streams.
    ns, ls = np.random.SeedSequence([seed, 73017]).spawn(2)
    noise = np.random.default_rng(ns).normal(0.0, .02, 1500)
    rolls = np.random.default_rng(ls).random(1500)
    wheel = trace['wheel_v_m_s'].tolist()
    speed = trace['body_v_m_s'].tolist()
    truth = trace['signed_progress_m'].tolist()
    positions = [0.]*4
    sse = [0.]*4
    queue = {}
    stats = Counter()
    offset = 0.
    for i in range(1, 1500):
        if (loss == 'random20' and rolls[i] < .2) or (loss == 'outage' and 601 <= i <= 800):
            stats['missing'] += 1
        else:
            queue[i+delay//20] = (i, speed[i] + float(noise[i]) + bias)
        for j in range(4):
            positions[j] += wheel[i]/50
        if i in queue:
            k, value = queue.pop(i)
            stats['received'] += 1
            positions[1] += (value-wheel[i])/50
            positions[2] += (value-wheel[k])/50
            if k <= 250:
                stats['calibration_n'] += 1
                offset += value-wheel[k]
            elif stats['calibration_n'] >= 100:
                positions[3] += (value-wheel[k]-offset/stats['calibration_n'])/50
        for j in range(4):
            sse[j] += (positions[j]-truth[i])**2
    result = {k: stats[k] for k in ('missing', 'received', 'calibration_n')}
    result['pending'] = len(queue)
    result['estimated_bias_m_s'] = offset/stats['calibration_n']
    for j, name in enumerate(METHODS):
        result[name+'_rmse_m'] = math.sqrt(sse[j]/1500)
        result[name+'_end_m'] = positions[j]-truth[-1]
    return result


def verify(path):
    pairs = read_grid(path)
    worst = 0.
    cached = None
    for key, row in sorted(pairs.items()):
        regime, seed, bias, loss, delay = key
        if cached != key[:2]:
            trace = run_paired_trial('figure_eight', regime, seed, return_traces=True)['traces']
            cached = key[:2]
        for field, target in reference(trace, seed, bias, loss, delay).items():
            actual = float(row[field])
            diff = abs(actual-target)
            if not math.isfinite(actual) or diff > 1e-10:
                raise ValueError(f'{key} {field}: {actual} vs {target}')
            worst = max(worst, diff)
    print(f'Passed {len(pairs)} rows. Maximum absolute difference {worst:.3g}')


if __name__ == '__main__':
    verify(Path(sys.argv[1]))
