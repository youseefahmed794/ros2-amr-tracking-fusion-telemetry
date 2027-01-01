"""Strict time-paired XY measurement for the isolated Gazebo AMR experiment.

No path-nearest matching, pose alignment, ROS receipt time, or extrapolation.
The analyzer has no ROS dependency and does not publish or change a controller.
"""
from bisect import bisect_left
from collections import Counter
from dataclasses import dataclass
from decimal import Decimal, InvalidOperation
import argparse
import hashlib
import json
import math
from pathlib import Path

NS = 1_000_000_000
POSE_STREAMS = ("truth", "reference", "estimate")
FRAME = ("odom", "base_link")
REFERENCE_BASIS = "cpp_controller_reference_in_odom"
SCHEMA = "amr-timed-xy-v1"


@dataclass(frozen=True)
class Point:
    ns: int
    x: float
    y: float


def valid_ns(value):
    return type(value) is int and value > 0


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def reference_record(raw):
    """Parse the actual C++ telemetry tick; ignore its cached estimated pose."""
    try:
        data = json.loads(raw, parse_float=Decimal)
        if not isinstance(data, dict):
            raise ValueError("non-object telemetry")
        if data.get("status") == "stopped":
            return {"kind": "stopped", "raw": raw}
        if any(type(data[key]) not in (int, Decimal)
               for key in ("stamp_sec", "timestamp_sec", "x_ref", "y_ref")):
            raise ValueError("non-numeric controller telemetry")
        stamp = Decimal(str(data["stamp_sec"])) * NS
        if not stamp.is_finite() or stamp != stamp.to_integral_value():
            raise ValueError("invalid stamp_sec precision")
        elapsed = float(data["timestamp_sec"])
        x, y = float(data["x_ref"]), float(data["y_ref"])
        # The reference is computed in the same coordinates as filtered odom.
        # Its JSON is unframed: frame labels are the inspected C++ contract,
        # not independent frame fields from that message.
        if not all(math.isfinite(v) for v in (elapsed, x, y)) or elapsed < 0:
            raise ValueError("invalid reference or elapsed")
        return {"kind": "reference", "stamp_ns": int(stamp),
                "elapsed_sec": elapsed, "x": x, "y": y,
                "frame_id": FRAME[0], "child_frame_id": FRAME[1],
                "frame_basis": REFERENCE_BASIS, "raw": raw}
    except (KeyError, TypeError, ValueError, InvalidOperation, OverflowError):
        return {"kind": "invalid", "stream": "reference", "raw": raw,
                "reason": "malformed_controller_telemetry"}


def collect(records):
    """Reject ambiguous source ordering; never sort away a clock reset."""
    points = {name: [] for name in POSE_STREAMS}
    issues = {name: Counter() for name in (*POSE_STREAMS, "clock")}
    seen = Counter()
    last = {}
    clock = []
    for record in records:
        kind = record.get("kind")
        if kind == "stopped":
            seen["stopped"] += 1
            continue
        if kind == "invalid":
            stream = record.get("stream")
            if stream not in issues:
                raise ValueError("unknown invalid stream")
            seen[stream] += 1
            issues[stream]["invalid"] += 1
            continue
        if kind not in issues:
            raise ValueError(f"unknown record kind: {kind!r}")
        seen[kind] += 1
        # Reparse controller raw JSON to make the time/reference independently
        # reproducible and catch a sidecar inconsistency.
        if kind == "reference":
            expected = reference_record(record.get("raw", ""))
            if any(record.get(key) != val for key, val in expected.items()):
                issues[kind]["raw_reference_mismatch"] += 1
                continue
        ns = record.get("stamp_ns")
        if type(ns) is int and ns == 0 and kind not in last:
            issues[kind]["startup_zero_stamp"] += 1
            continue
        if not valid_ns(ns):
            issues[kind]["invalid_stamp"] += 1
            continue
        prev = last.get(kind)
        if prev is not None and ns < prev:
            issues[kind]["backwards_or_epoch_reset"] += 1
            continue
        if prev is not None and ns == prev:
            issues[kind]["duplicate_stamp"] += 1
            continue
        # Update ordering before validating coordinates or frames, so an
        # invalid sample cannot mask a later backwards stamp.
        last[kind] = ns
        if kind == "clock":
            clock.append(ns)
            continue
        if (record.get("frame_id"), record.get("child_frame_id")) != FRAME:
            issues[kind]["frame_mismatch"] += 1
            continue
        x, y = record.get("x"), record.get("y")
        if not finite(x) or not finite(y):
            issues[kind]["nonfinite_or_invalid_xy"] += 1
            continue
        points[kind].append(Point(ns, float(x), float(y)))
    return points, clock, issues, seen


def hard_issues(counter, stream):
    allowed = {"startup_zero_stamp"}
    if stream == "clock":
        # Repeat clock samples can be a paused clock, not a second epoch.
        # Duration and source span still have to pass independently.
        allowed.add("duplicate_stamp")
    return {key: n for key, n in counter.items() if key not in allowed and n}


def interpolate(truth, stamps, ns, max_gap_ns):
    """Return exact or linear bracketed truth; no extrapolation."""
    i = bisect_left(stamps, ns)
    if i < len(truth) and stamps[i] == ns:
        return truth[i].x, truth[i].y, "exact"
    if i == 0 or i == len(truth):
        return None, None, "outside_truth_support"
    lo, hi = truth[i - 1], truth[i]
    if hi.ns - lo.ns > max_gap_ns:
        return None, None, "truth_gap"
    a = (ns - lo.ns) / (hi.ns - lo.ns)
    return (1-a)*lo.x + a*hi.x, (1-a)*lo.y + a*hi.y, "interpolated"


def analyze(records, manifest):
    """Compute two independently paired metrics in a declared single epoch."""
    if manifest.get("schema") != SCHEMA:
        raise ValueError("manifest schema mismatch")
    start, end = manifest["window_start_ns"], manifest["window_end_ns"]
    max_gap_ns = manifest["max_truth_gap_ns"]
    max_query_gap_ns = manifest["max_query_gap_ns"]
    min_pairs = manifest["min_pairs"]
    min_coverage = manifest["min_coverage"]
    # The capture runner predeclares these bounds without choosing them from results.
    if (not all(valid_ns(v) for v in (start, end, max_gap_ns, max_query_gap_ns, min_pairs))
            or end <= start or not finite(min_coverage) or not 0 < min_coverage <= 1):
        raise ValueError("invalid manifest bounds")
    points, clock, issues, seen = collect(records)
    truth = points["truth"]
    # Restrict interpolation support to the observed clock epoch. A few
    # messages can precede/follow the subscriber's clock coverage; record
    # these explicitly rather than extrapolating the clock observation.
    bounded_truth = [p for p in truth if clock and clock[0] <= p.ns <= clock[-1]]
    stamps = [p.ns for p in bounded_truth]
    global_failures = []
    if manifest.get("capture_status") != "complete":
        global_failures.append("incomplete_capture")
    if hard_issues(issues["clock"], "clock"):
        global_failures.append("clock_invalid_or_reset")
    if not clock or not (clock[0] <= start < end <= clock[-1]):
        global_failures.append("declared_window_not_supported_by_clock")
    if hard_issues(issues["truth"], "truth"):
        global_failures.append("truth_stream_integrity")
    # Verify the expected X/Y origin without shifting any data. The exact
    # zero-X/Y/yaw spawn and fixed frame contract are established by source.
    # Initial raw samples must be near origin, otherwise frame/origin
    # assumptions are not validated for this capture.
    origin_tol = manifest["origin_tolerance_m"]
    if not finite(origin_tol) or origin_tol <= 0:
        raise ValueError("invalid origin tolerance")
    if not truth or math.hypot(truth[0].x, truth[0].y) > origin_tol:
        global_failures.append("truth_initial_origin_unverified")
    estimate_initial_ok = bool(points["estimate"]) and math.hypot(
        points["estimate"][0].x, points["estimate"][0].y) <= origin_tol
    integrity = {}
    for kind in POSE_STREAMS:
        ps = points[kind]
        stamps_kind = [p.ns for p in ps]
        # These are observed source stamps, not inferred availability at
        # a nominal frequency (ROS telemetry has no packet sequence).
        integrity[kind] = {
            "received": seen[kind], "accepted": len(ps),
            "issues": dict(issues[kind]),
            "first_stamp_ns": stamps_kind[0] if ps else None,
            "last_stamp_ns": stamps_kind[-1] if ps else None,
            "first_xy_m": [ps[0].x, ps[0].y] if ps else None,
            "max_observed_source_gap_ns": max(
                (b-a for a, b in zip(stamps_kind, stamps_kind[1:])), default=None),
        }
    results = {}
    for stream, label in (("reference", "tracking"), ("estimate", "estimation")):
        query = [p for p in points[stream] if start <= p.ns <= end]
        counts = Counter()
        errors = []
        matched_ns = []
        for p in query:
            x, y, status = interpolate(bounded_truth, stamps, p.ns, max_gap_ns)
            counts[status] += 1
            if x is not None:
                error = math.hypot(p.x-x, p.y-y)
                if not math.isfinite(error):
                    counts[status] -= 1
                    counts["nonfinite_pair_error"] += 1
                else:
                    errors.append(error)
                    matched_ns.append(p.ns)
        n = len(query)
        paired = len(errors)
        coverage = paired / n if n else 0.0
        support = ((matched_ns[-1]-matched_ns[0])/(end-start)
                   if paired >= 2 else 0.0)
        # Gaps include leading/trailing lack of support. An observed high
        # pair ratio cannot pass with only a short burst of query samples.
        edges = [start, *matched_ns, end]
        largest_gap = max(b-a for a,b in zip(edges, edges[1:]))
        failures = list(global_failures)
        if hard_issues(issues[stream], stream):
            failures.append("query_stream_integrity")
        if stream == "estimate" and not estimate_initial_ok:
            failures.append("estimate_initial_origin_unverified")
        if counts["nonfinite_pair_error"]:
            failures.append("nonfinite_pair_error")
        if paired < min_pairs:
            failures.append("too_few_pairs")
        if coverage < min_coverage:
            failures.append("insufficient_observed_pair_coverage")
        if support < min_coverage:
            failures.append("insufficient_time_span")
        if largest_gap > max_query_gap_ns:
            failures.append("paired_sample_gap")
        passed = not failures
        # Scaled sum avoids overflow in squaring large finite errors.
        scale = max(errors, default=0.0)
        rmse = scale*math.sqrt(math.fsum((e/scale)**2 for e in errors)/paired) if passed and scale else 0.0
        results[label] = {
            "passed": passed, "failures": failures, "window_queries": n,
            "paired": paired, "pair_counts": dict(counts),
            "before_window": sum(p.ns < start for p in points[stream]),
            "after_window": sum(p.ns > end for p in points[stream]),
            "observed_pair_coverage": coverage, "paired_time_span_fraction": support,
            "largest_paired_gap_ns": largest_gap,
            # Invalid evidence does not carry a numerical accuracy claim.
            "rmse_m": rmse if passed else None,
        }
    return {"schema": SCHEMA, "manifest": manifest, "passed": all(
        result["passed"] for result in results.values()),
        "clock": {"received": seen["clock"], "accepted": len(clock),
                  "issues": dict(issues["clock"]),
                  "first_stamp_ns": clock[0] if clock else None,
                  "last_stamp_ns": clock[-1] if clock else None},
        "truth_outside_observed_clock": len(truth)-len(bounded_truth),
        "stopped_telemetry_received": seen["stopped"],
        "streams": integrity, "metrics": results}


def read_report(records_path, manifest_path):
    raw = records_path.read_bytes()
    manifest_bytes = manifest_path.read_bytes()
    manifest = json.loads(manifest_bytes)
    records = [json.loads(line) for line in raw.splitlines() if line.strip()]
    report = analyze(records, manifest)
    report["records_sha256"] = hashlib.sha256(raw).hexdigest()
    report["manifest_sha256"] = hashlib.sha256(manifest_bytes).hexdigest()
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--records", required=True, type=Path)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    report = read_report(args.records, args.manifest)
    with args.output.open("x") as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write("\n")
    print(json.dumps(report["metrics"], indent=2))
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
