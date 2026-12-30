#!/usr/bin/env python3
"""Reproduce the fixed offline experiment in a new directory."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import platform
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from ros2_amr_nmpc_telemetry.forward_cue import METHODS, trial_rows  # noqa: E402
from ros2_amr_nmpc_telemetry.twin_experiment import (  # noqa: E402
    run_paired_trial, verify_frozen_archive_hashes,
)

REGIMES = ('nominal', 'slip_linear_only', 'slip_yaw_only', 'slip_matched')
SEEDS = range(41001, 41021)


def check_sources(root):
    # The historical JSON contains seven hashes. Its replay script was added later.
    archive = root / 'docs/research/twin-audit-2026-11-22/twin_model_mismatch_evidence.json'
    if hashlib.sha256(archive.read_bytes()).hexdigest() != '378aad5a429c5f517ac13894a663168ac39da097cf7361b8ab908d4d2fa349f4':
        raise ValueError('Unexpected archive reference')
    frozen = verify_frozen_archive_hashes(root)
    if frozen['scripts/reproduce_twin_audit.py'] != (
            '2fce2cc7b30161f776e90a9bdc49f3e9d51272b8fce57fbd3ac63006b54ff5a1'):
        raise ValueError('Unexpected replay script')
    return frozen


def write_csv(path, rows):
    with path.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


def summarize(rows):
    groups = {}
    fields = ('regime', 'bias_m_s', 'loss', 'delay_ms')
    for row in rows:
        key = tuple(row[f] for f in fields)
        groups.setdefault(key, []).append(row)
    if len(groups) != len(REGIMES)*18:
        raise ValueError('Incomplete grid')
    for key, group in groups.items():
        if sorted(r['seed'] for r in group) != list(SEEDS):
            raise ValueError('Missing or duplicate seed')
        out = dict(zip(fields, key), n=len(group))
        for method in METHODS:
            col = method + '_rmse_m'
            out[col] = float(np.mean([r[col] for r in group]))
        for baseline in ('wheel', 'arrival'):
            diff = np.array([r['aligned_rmse_m'] - r[baseline+'_rmse_m'] for r in group])
            out['aligned_minus_'+baseline+'_m'] = float(diff.mean())
            out['aligned_beats_'+baseline] = int((diff < -1e-12).sum())
        yield out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination', type=Path)
    out = parser.parse_args().destination
    frozen = check_sources(ROOT)
    out.mkdir(parents=True, exist_ok=False)
    rows = []
    for seed in SEEDS:
        for regime in REGIMES:
            run = run_paired_trial('figure_eight', regime, seed, return_traces=True)
            rows.extend(trial_rows(regime, seed, run['traces']))
    summary = list(summarize(rows))
    write_csv(out/'pairs.csv', rows)
    write_csv(out/'means.csv', summary)
    manifest = dict(python=platform.python_version(), numpy=np.__version__,
                    trajectory='figure_eight', seeds=list(SEEDS), regimes=REGIMES,
                    trials=len(SEEDS)*len(REGIMES), rows=len(rows), frozen_sha256=frozen,
                    csv_sha256={f.name: hashlib.sha256(f.read_bytes()).hexdigest()
                                for f in sorted(out.glob('*.csv'))})
    (out/'manifest.json').write_text(json.dumps(manifest, indent=2, sort_keys=True)+'\n',
                                     encoding='utf-8')
    print(f"{manifest['trials']} paired simulator traces, {len(rows)} rows, {len(summary)} cells")


if __name__ == '__main__':
    main()
