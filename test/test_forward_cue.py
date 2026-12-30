"""Offline tests for signed forward progress. No ROS, displays or hardware."""
import unittest

import numpy as np

from ros2_amr_nmpc_telemetry.forward_cue import (
    DT, METHODS, estimate, synthetic_inputs, trial_rows,
)
from ros2_amr_nmpc_telemetry.twin_experiment import run_paired_trial


class ForwardCueTests(unittest.TestCase):
    def test_late_measurement_only_amends_current_output(self):
        r = estimate([0, 2, 3, 1], [0, 1, 0, 0], [False, True, False, False], 2)
        np.testing.assert_allclose(r.progress_m['aligned'], [0, .04, .10, .10])
        np.testing.assert_allclose(r.progress_m['arrival'], [0, .04, .10, .12])
        self.assertEqual((r.received, r.pending, r.missing), (1, 0, 2))

    def test_zero_latency_pairs_equally(self):
        r = estimate([20, 3, 2], [20, 5, 9], [True, True, True], 0)
        np.testing.assert_array_equal(r.progress_m['aligned'], r.progress_m['arrival'])
        np.testing.assert_allclose(r.progress_m['aligned'], [0, .10, .28])

    def test_reverse_motion_is_signed(self):
        r = estimate([0, -1, -1, 1], [0]*4, [False]*4, 0)
        for m in METHODS:
            np.testing.assert_allclose(r.progress_m[m], [0, -.02, -.04, -.02])

    def test_no_lookahead_with_calibration(self):
        rng = np.random.default_rng(71)
        wheel, cue = rng.normal(size=(2, 410))
        mask = rng.random(410) > .15
        result = estimate(wheel, cue, mask, 10)
        for n in (1, 10, 11, 109, 155, 260, 261, 262, 340):
            partial = estimate(wheel[:n], cue[:n], mask[:n], 10)
            for m in METHODS:
                np.testing.assert_array_equal(partial.progress_m[m], result.progress_m[m][:n])

    def test_masked_and_undelivered_values_have_no_effect(self):
        a = [0, 7, 8, 9]
        b = [8, -18, -3, 12]
        r = estimate(a, b, [True, False, True, True], 2)
        for m in METHODS:
            np.testing.assert_array_equal(r.progress_m[m], r.progress_m['wheel'])
        self.assertEqual((r.received, r.pending, r.missing), (0, 2, 1))

    def test_bias_fit_is_frozen(self):
        w = np.ones(300)
        v = w + .04
        v[251:] -= .2
        r = estimate(w, v, np.ones(300, bool), 10)
        self.assertEqual(r.calibration_n, 250)
        self.assertAlmostEqual(r.bias_estimate, .04)
        self.assertAlmostEqual(r.progress_m['calibrated'][-1], (299-39*.2)*DT)

    def test_sparse_calibration_falls_back(self):
        mask = np.ones(301, bool)
        mask[100:251] = False
        r = estimate(np.zeros(301), np.ones(301), mask, 0)
        self.assertEqual(r.calibration_n, 99)
        self.assertIsNone(r.bias_estimate)
        np.testing.assert_array_equal(r.progress_m['calibrated'], np.zeros(301))

    def test_lag_longer_than_run(self):
        r = estimate([0, 1, 1], [0]*3, [True]*3, 9)
        self.assertEqual(r.pending, 2)
        self.assertEqual(r.received, 0)

    def test_rejects_invalid_delays(self):
        for lag in (-1, False, 1.25):
            with self.assertRaises(ValueError):
                estimate([0], [0], [True], lag)

    def test_rejects_bad_streams(self):
        for args in (([0], [np.inf], [True]), ([np.nan], [0], [True]),
                     ([0], [0, 1], [True]), ([0], [0], [1]),
                     ([], [], []), ([[1]], [0], [True])):
            with self.assertRaises(ValueError):
                estimate(*args, 0)

    def test_clock_and_fault_boundaries(self):
        with self.assertRaises(ValueError):
            synthetic_inputs([0, .04], [1, 1], 4)
        _, masks = synthetic_inputs(np.arange(1500)*DT, np.ones(1500), 1)
        lost = np.flatnonzero(~masks['outage'])
        np.testing.assert_array_equal(lost, np.arange(601, 801))

    def test_delay_error_is_independent_of_cue_values(self):
        rng = np.random.default_rng(9)
        w = rng.normal(size=410)
        mask = rng.random(410) > .2
        i = np.flatnonzero(mask[1:-10]) + 1
        offset = np.zeros(len(w))
        offset[i+10] = w[i] - w[i+10]
        for bias in (0, .04, -.2):
            r = estimate(w, rng.normal(size=410)+bias, mask, 10)
            np.testing.assert_allclose(r.progress_m['arrival'] - r.progress_m['aligned'],
                                       DT*np.cumsum(offset), rtol=0, atol=1e-13)

    def test_full_grid_per_trace_and_determinism(self):
        t = np.arange(1500)*DT
        trace = {'t': t, 'body_v_m_s': np.ones_like(t),
                 'wheel_v_m_s': np.ones_like(t), 'signed_progress_m': t}
        rows = list(trial_rows('nominal', 42, trace))
        self.assertEqual(rows, list(trial_rows('nominal', 42, trace)))
        self.assertEqual(len({(r['bias_m_s'], r['loss'], r['delay_ms']) for r in rows}), 18)
        for r in rows:
            self.assertEqual(r['received']+r['pending']+r['missing'], 1499)
            self.assertLess(r['wheel_rmse_m'], 1e-12)

    def test_opt_in_traces_preserve_original_scores(self):
        for regime in ('nominal', 'slip_matched'):
            args = ('figure_eight', regime, 91)
            kw = dict(duration=.6, fault_window=(.2, .4))
            r = run_paired_trial(*args, return_traces=True, **kw)
            trace = r.pop('traces')
            self.assertEqual(r, run_paired_trial(*args, **kw))
            for key in ('wheel_v_m_s', 'body_v_m_s', 'signed_progress_m'):
                self.assertEqual(len(trace[key]), 30)
            self.assertEqual(trace['signed_progress_m'][0], 0.)
            self.assertGreater(trace['signed_progress_m'][-1], 0.)


if __name__ == '__main__':
    unittest.main()
