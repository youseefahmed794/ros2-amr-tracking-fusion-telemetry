"""Offline, sample-weighted planar errors on one simulation clock and frame."""
from bisect import bisect_left
from math import hypot, isfinite, sqrt

NS = 1_000_000_000
MAX_GAP_NS = 100_000_000


def _finite(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and isfinite(value)


def controller_reference(value):
    """Read the C++ absolute ROS stamp, never the elapsed trajectory time."""
    if not isinstance(value, dict):
        raise ValueError("Expected a telemetry object")
    if value.get("status") == "stopped":
        return None
    fields = ("stamp_sec", "x_ref", "y_ref")
    if not all(_finite(value.get(key)) for key in fields) or value["stamp_sec"] < 0:
        raise ValueError("Missing or invalid absolute stamp or reference position")
    # JSON is published with six decimals. Rounding cannot recover lost precision.
    return (round(value["stamp_sec"] * NS), value["x_ref"], value["y_ref"])


def odometry_position(message):
    if message.header.frame_id != "odom" or message.child_frame_id != "base_link":
        raise ValueError("Expected odom / base_link odometry")
    stamp = message.header.stamp
    if not 0 <= stamp.nanosec < NS:
        raise ValueError("Invalid nanosecond field")
    position = message.pose.pose.position
    return (stamp.sec * NS + stamp.nanosec, position.x, position.y)


def _validate(rows):
    previous = -1
    for t, x, y in rows:
        if type(t) is not int or t <= previous or not (_finite(x) and _finite(y)):
            raise ValueError("Expected increasing nonnegative integer ns and finite XY")
        previous = t


def evaluate(truth, samples, max_gap_ns=MAX_GAP_NS):
    """Compare (ns, x_m, y_m) triples in acquisition order, without extrapolation."""
    if type(max_gap_ns) is not int or max_gap_ns <= 0:
        raise ValueError("max_gap_ns must be a positive integer")
    truth, samples = list(truth), list(samples)
    _validate(truth)
    _validate(samples)
    stamps = [p[0] for p in truth]
    outside = gaps = exact = 0
    errors, paired_stamps = [], []
    for t, x, y in samples:
        i = bisect_left(stamps, t)
        if i < len(stamps) and stamps[i] == t:
            _, tx, ty = truth[i]
            exact += 1
        elif i == 0 or i == len(stamps):
            outside += 1
            continue
        else:
            ta, xa, ya = truth[i - 1]
            tb, xb, yb = truth[i]
            if tb - ta > max_gap_ns:
                gaps += 1
                continue
            w = (t - ta) / (tb - ta)
            tx = (1 - w) * xa + w * xb
            ty = (1 - w) * ya + w * yb
        error = hypot(tx - x, ty - y)
        if not isfinite(error):
            raise ValueError("Non-finite planar error")
        errors.append(error)
        paired_stamps.append(t)
    n = len(errors)
    # Scale first so squaring a finite distance cannot overflow.
    scale = max(errors, default=0.0)
    rms = scale * sqrt(sum((e / scale) ** 2 for e in errors) / n) if scale else 0.0
    return {
        "rmse_m": rms if n else None, "paired": n, "requested": len(samples),
        "coverage": n / len(samples) if samples else None,
        "outside": outside, "gap_rejected": gaps, "exact": exact,
        "interpolated": n - exact, "max_gap_ns": max_gap_ns,
        "first_paired_ns": paired_stamps[0] if n else None,
        "last_paired_ns": paired_stamps[-1] if n else None,
        "largest_spacing_ns": max((b - a for a, b in zip(paired_stamps, paired_stamps[1:])),
                                  default=None),
    }


def score_window(truth, reference, state, start_ns, end_ns):
    """Retain bracketing truth outside the half-open scoring window."""
    if type(start_ns) is not int or type(end_ns) is not int or not 0 <= start_ns < end_ns:
        raise ValueError("Invalid measurement window")
    truth = list(truth)
    result = {}
    for key, data in (("tracking", reference), ("estimation", state)):
        rows = list(data)
        _validate(rows)
        result[key] = evaluate(truth, (row for row in rows if start_ns <= row[0] < end_ns))
    return result


def check_coverage(scores, start_ns, end_ns):
    """Fail closed if either stream lacks enough pairs or a portion of the window."""
    for name, report in scores.items():
        if report["paired"] <= 100 or report["coverage"] < 0.95:
            raise ValueError(f"Insufficient {name} coverage")
        if max(report["first_paired_ns"] - start_ns, end_ns - report["last_paired_ns"],
               report["largest_spacing_ns"]) > 500_000_000:
            raise ValueError(f"Missing {name} interval longer than 0.5 s")
