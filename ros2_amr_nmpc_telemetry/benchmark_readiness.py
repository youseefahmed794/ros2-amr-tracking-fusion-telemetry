"""Predeclared observer pre-arm evidence; no ROS dependency or motion."""
import math

from .timed_benchmark import FRAME, NS, finite, valid_ns

PREARM_NS = NS
ORIGIN_M = 0.10
STREAMS = ("clock", "truth", "estimate")
TOPICS = ("/clock", "/ground_truth", "/odometry/filtered")
MAX_GAPS = {"clock": 250_000_000, "truth": 80_000_000, "estimate": 250_000_000}
RECENT_NS = 80_000_000


class Readiness:
    """Require continuous observed source support at the original zero origin.

    Do not reset evidence or search for a favorable interval. Bad pre-arm
    data permanently rejects the attempt before the controller starts.
    """
    def __init__(self):
        self.streams = {k: dict(first_ns=None, last_ns=None, positive_count=0,
                               max_gap_ns=0, max_origin_m=0.0) for k in STREAMS}
        self.failures = []
        self.record_count = 0

    def fail(self, reason):
        if reason not in self.failures:
            self.failures.append(reason)

    def observe(self, row):
        self.record_count += 1
        kind = row.get("kind")
        if kind not in STREAMS:
            self.fail("controller_or_unexpected_record_before_arm")
            return
        s = self.streams[kind]
        ns = row.get("stamp_ns")
        if type(ns) is int and ns == 0 and s["first_ns"] is None:
            return
        if not valid_ns(ns):
            self.fail(kind + "_invalid_stamp")
            return
        if kind != "clock":
            if (row.get("frame_id"), row.get("child_frame_id")) != FRAME:
                self.fail(kind + "_frame")
                return
            if not finite(row.get("x")) or not finite(row.get("y")):
                self.fail(kind + "_nonfinite_pose")
                return
            radius = math.hypot(row["x"], row["y"])
            s["max_origin_m"] = max(s["max_origin_m"], radius)
            if radius > ORIGIN_M:
                self.fail(kind + "_outside_origin")
        if s["last_ns"] is not None:
            gap = ns - s["last_ns"]
            if gap < 0 or (gap == 0 and kind != "clock"):
                self.fail(kind + "_nonmonotonic")
                return
            if gap == 0:
                return
            s["max_gap_ns"] = max(s["max_gap_ns"], gap)
            if gap > MAX_GAPS[kind]:
                self.fail(kind + "_prearm_source_gap")
        else:
            s["first_ns"] = ns
        s["last_ns"] = ns
        s["positive_count"] += 1

    def snapshot(self, graph, matched, controller_graph):
        counts_ok = all(graph.get(t) == 1 and matched.get(t) == 1 for t in TOPICS)
        excluded = all(controller_graph.get(t) == 0 for t in ("/cmd_vel", "/controller/telemetry_json"))
        if not excluded:
            self.fail("controller_present_before_arm")
        available = all(s["first_ns"] is not None for s in self.streams.values())
        common_start = common_end = None
        recent = False
        if available:
            common_start = max(s["first_ns"] for s in self.streams.values())
            common_end = min(s["last_ns"] for s in self.streams.values())
            clock = self.streams["clock"]["last_ns"]
            # Match counts alone are insufficient. All three actual received streams
            # need common continuous positive source support, and current pose data.
            recent = all(0 <= clock - self.streams[k]["last_ns"] <= RECENT_NS
                         for k in ("truth", "estimate"))
        passed = (not self.failures and counts_ok and excluded and available and recent and
                  common_end-common_start >= PREARM_NS)
        return dict(passed=bool(passed), failures=list(self.failures),
                    record_count=self.record_count,
                    streams={k: dict(v) for k, v in self.streams.items()},
                    graph_counts=dict(graph), matched_publisher_counts=dict(matched),
                    controller_graph_counts=dict(controller_graph),
                    common_start_ns=common_start, common_end_ns=common_end,
                    recent_pose_support=recent)
