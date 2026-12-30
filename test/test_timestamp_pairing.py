"""Deterministic offline vectors. No ROS, external data or motion commands."""
import json
from math import inf, nan, sqrt
from types import SimpleNamespace as Obj
import unittest

from ros2_amr_nmpc_telemetry.timestamp_pairing import (
    NS, check_coverage, controller_reference, evaluate, odometry_position, score_window,
)

MS = 1_000_000


class PairingTests(unittest.TestCase):
    def test_delayed_callback_on_unit_speed_line(self):
        truth = [(i * 20 * MS, i * .02, 0) for i in range(1001)]
        ref = [((40*i + 10)*MS, .04*i + .01, 0) for i in range(500)]
        # Truth arrives 25 ms late. The old last-arrival rule lags by 30 ms.
        old = [x - max(row[1] for row in truth if row[0]+25*MS <= t)
               for t, x, _ in ref[1:]]
        self.assertAlmostEqual(sqrt(sum(x*x for x in old) / len(old)), .03)
        result = evaluate(truth, ref)
        self.assertEqual(result["interpolated"], 500)
        self.assertLess(result["rmse_m"], 1e-13)

    def test_absolute_ros_stamp_over_elapsed_time(self):
        self.assertEqual(controller_reference(dict(stamp_sec=12.345678, timestamp_sec=.2,
                                                   x_ref=2, y_ref=3)), (12345678000, 2, 3))
        self.assertIsNone(controller_reference({"status": "stopped"}))
        for value in (None, {}, {"timestamp_sec": .1, "x_ref": 1, "y_ref": 2},
                      {"stamp_sec": True, "x_ref": 1, "y_ref": 2}):
            with self.assertRaises(ValueError):
                controller_reference(value)

    def test_odometry_stamp_and_frame(self):
        msg = Obj(header=Obj(frame_id="odom", stamp=Obj(sec=4, nanosec=1)),
                  child_frame_id="base_link", pose=Obj(pose=Obj(position=Obj(x=1, y=3))))
        self.assertEqual(odometry_position(msg), (4 * NS + 1, 1, 3))
        msg.header.frame_id = "map"
        with self.assertRaises(ValueError):
            odometry_position(msg)
        msg.header.frame_id = "odom"
        msg.header.stamp.nanosec = NS
        with self.assertRaises(ValueError):
            odometry_position(msg)

    def test_exact_endpoints_remain_valid_across_large_gap(self):
        report = evaluate([(1, 0, 0), (NS, 3, 4)],
                          [(t, 0, 0) for t in [0, 1, 3, NS, NS+1]])
        self.assertEqual((report["exact"], report["gap_rejected"], report["outside"]), (2, 1, 2))
        self.assertEqual(report["coverage"], .4)
        self.assertAlmostEqual(report["rmse_m"], sqrt(12.5))

    def test_gap_boundary_at_large_epoch_is_exact(self):
        t = 1_800_000_000 * NS
        report = evaluate([(t, 0, 0), (t+100*MS, 6, 8), (t+200*MS+1, 6, 8)],
                          [(t+50*MS, 0, 0), (t+150*MS, 0, 0)])
        self.assertEqual((report["rmse_m"], report["gap_rejected"]), (5, 1))

    def test_reject_duplicates_resets_nonfinite_and_boolean(self):
        for bad in ([(1, 0, 0), (1, 0, 0)], [(2, 0, 0), (0, 0, 0)], [(-1, 1, 1)],
                    [(0, nan, 3)], [(0, 1, inf)], [(1.2, 0, 0)], [(0, True, 1)]):
            for args in ((bad, []), ([], bad)):
                with self.assertRaises(ValueError):
                    evaluate(*args)
        for gap in (-1, 0, nan, inf, True):
            with self.assertRaises(ValueError):
                evaluate([], [], gap)

    def test_empty_is_never_a_zero_error(self):
        self.assertIsNone(evaluate([], [])["coverage"])
        self.assertIsNone(evaluate([], [(0, 3, 4)])["rmse_m"])
        self.assertEqual(evaluate([], [(0, 3, 4)])["coverage"], 0)

    def test_independent_clocks_and_json_replay(self):
        payload = dict(truth=[(0, 0, 0), (10, 10, 0)], reference=[(2, 2, 3), (9, 50, 20)],
                       state=[(1, 90, 90), (4, 4, 0)], start_ns=2, end_ns=9)
        scored = score_window(**payload)
        self.assertEqual(scored["tracking"]["rmse_m"], 3)
        self.assertEqual(scored["estimation"]["rmse_m"], 0)
        self.assertEqual(scored, score_window(**json.loads(json.dumps(payload))))
        with self.assertRaises(ValueError):
            check_coverage(scored, 2, 9)

    def test_gaps_in_sample_stream_are_visible_even_at_full_pairing(self):
        trace = [(t*MS, 1, 2) for t in range(0, 20_000, 40)]
        scores = score_window(trace, trace, trace, 0, 20*NS)
        check_coverage(scores, 0, 20*NS)
        for partial in (trace[20:], trace[:-20], trace[:200]+trace[220:]):
            scores = score_window(trace, partial, trace, 0, 20*NS)
            self.assertEqual(scores["tracking"]["coverage"], 1)
            with self.assertRaises(ValueError):
                check_coverage(scores, 0, 20*NS)

    def test_low_pairing_coverage(self):
        trace = [(t*MS, 1, 2) for t in range(0, 20_000, 40)]
        scores = score_window(trace[::3], trace, trace, 0, 20*NS)
        self.assertGreater(scores["tracking"]["paired"], 100)
        with self.assertRaises(ValueError):
            check_coverage(scores, 0, 20*NS)


if __name__ == "__main__":
    unittest.main()
