"""Independent synthetic fixtures for timing semantics and fail-closed behavior."""
import json
import math
import subprocess
import sys

import pytest

from ros2_amr_nmpc_telemetry.timed_benchmark import (
    NS, SCHEMA, analyze, reference_record, read_report)


# Deliberately small fixture thresholds, separate from the live benchmark's
# 10-second predeclared gate. Seconds start at 1 because zero is invalid.
def manifest(**changes):
    m = dict(schema=SCHEMA, capture_status="complete", window_start_ns=2*NS,
             window_end_ns=4*NS, max_truth_gap_ns=NS, max_query_gap_ns=NS,
             min_pairs=3, min_coverage=1.0, origin_tolerance_m=0.1)
    m.update(changes)
    return m


def pose(kind, t, x, y=0, frame="odom", child="base_link"):
    return dict(kind=kind, stamp_ns=round(t*NS), x=x, y=y,
                frame_id=frame, child_frame_id=child)


def clock(t):
    return dict(kind="clock", stamp_ns=round(t*NS))


def ref(t, x, y=0, elapsed=None, **other):
    # Fake controller cached estimates/errors are intentionally wrong.
    raw = json.dumps(dict(stamp_sec=t, timestamp_sec=t-1 if elapsed is None else elapsed, x_ref=x, y_ref=y,
                          x=99, y=99, tracking_error_m=999, **other))
    return reference_record(raw)


def basic():
    records = [clock(1), clock(2), clock(3), clock(4), clock(5)]
    records += [pose("truth", t, t-1) for t in range(1, 6)]
    records += [pose("estimate", t, t-1) for t in range(1, 6)]
    records += [ref(t, t) for t in range(1, 6)]
    return records


def test_independent_metrics_ignore_cached_estimate():
    report = analyze(basic(), manifest())
    assert report["passed"]
    assert report["metrics"]["tracking"]["rmse_m"] == pytest.approx(1)
    assert report["metrics"]["estimation"]["rmse_m"] == 0
    assert report["metrics"]["tracking"]["pair_counts"] == {"exact": 3}


def test_interpolation_not_nearest_sample():
    records = basic()
    records = [r for r in records if r["kind"] != "reference"]
    records += [ref(t, t-1) for t in [2, 2.5, 3, 3.5, 4]]
    report = analyze(records, manifest())
    assert report["passed"]
    assert report["metrics"]["tracking"]["rmse_m"] == 0
    assert report["metrics"]["tracking"]["pair_counts"] == {"exact": 3, "interpolated": 2}


def xy(t):
    return 3*math.sin(0.25*t), 3*math.sin(0.25*t)*math.cos(0.25*t)


def test_figure_eight_wrong_time_can_be_on_path():
    # Truth at the point taken from t=4, while assigned reference t=6.
    # Both have coordinates on the curve, so geometric distance is zero.
    truth_at_wrong_time = xy(4)
    target = xy(6)
    path = [xy(k*0.04) for k in range(630)]
    assert min(math.dist(truth_at_wrong_time, p) for p in path) == 0
    records = [clock(1), clock(6), clock(7), pose("truth", 1, 0)]
    records += [pose("truth", t, *xy(t-2)) for t in (6, 7)]
    records += [pose("estimate", 1, 0)]
    records += [pose("estimate", t, *xy(t-2)) for t in (6, 7)]
    records += [ref(t, *xy(t), elapsed=t) for t in (6, 7)]
    m = manifest(window_start_ns=6*NS, window_end_ns=7*NS, min_pairs=2)
    report = analyze(records, m)
    assert report["passed"]
    assert math.dist(truth_at_wrong_time, target) == pytest.approx(1.243707615, abs=1e-8)
    expected = math.sqrt(sum(math.dist(xy(t-2), xy(t))**2 for t in (6, 7))/2)
    assert report["metrics"]["tracking"]["rmse_m"] == pytest.approx(expected)
    assert report["metrics"]["estimation"]["rmse_m"] == 0


@pytest.mark.parametrize("kind", ["truth", "estimate", "reference"])
def test_duplicate_point_is_not_silently_sorted_or_deduped(kind):
    records = basic()
    i = next(i for i,r in enumerate(records) if r["kind"] == kind)
    records.insert(i+1, dict(records[i]))
    report = analyze(records, manifest())
    metrics = ("tracking", "estimation") if kind == "truth" else (
        "estimation" if kind == "estimate" else "tracking",)
    for metric in metrics:
        assert report["metrics"][metric]["rmse_m"] is None
    assert report["streams"][kind]["issues"]["duplicate_stamp"] == 1
    assert not report["passed"]


@pytest.mark.parametrize("kind", ["truth", "estimate", "reference", "clock"])
def test_epoch_reset_is_fail_closed(kind):
    records = basic()
    records.append(next(r for r in records if r["kind"] == kind))
    report = analyze(records, manifest())
    assert not report["passed"]
    group = report["clock"] if kind == "clock" else report["streams"][kind]
    assert group["issues"]["backwards_or_epoch_reset"] == 1


def test_startup_zero_rejected_and_counted():
    records = [clock(0), pose("truth", 0, 0), pose("estimate", 0, 0)] + basic()
    report = analyze(records, manifest())
    assert report["passed"]
    assert report["clock"]["issues"]["startup_zero_stamp"] == 1
    assert report["streams"]["truth"]["issues"]["startup_zero_stamp"] == 1


def test_zero_after_valid_fails():
    records = basic() + [pose("estimate", 0, 0)]
    assert analyze(records, manifest())["metrics"]["estimation"]["rmse_m"] is None


def test_repeat_clock_allowed_but_reset_not_allowed():
    records = basic()
    records.insert(2, clock(2))
    report = analyze(records, manifest())
    assert report["passed"] and report["clock"]["issues"]["duplicate_stamp"] == 1


@pytest.mark.parametrize("field", ["frame_id", "child_frame_id"])
def test_no_transform_or_frame_fitting(field):
    records = basic()
    sample = next(r for r in records if r["kind"] == "truth")
    sample[field] = "wrong"
    report = analyze(records, manifest())
    assert not report["passed"]
    assert report["streams"]["truth"]["issues"]["frame_mismatch"] == 1


def test_missing_bracket_never_extrapolates():
    records = [r for r in basic() if not (
        r["kind"] == "truth" and r["stamp_ns"] >= 4*NS)]
    report = analyze(records, manifest())
    assert not report["passed"]
    assert report["metrics"]["tracking"]["pair_counts"]["outside_truth_support"] == 1
    assert report["metrics"]["tracking"]["rmse_m"] is None


def test_truth_gap_not_interpolated():
    records = [r for r in basic() if not (
        r["kind"] == "truth" and r["stamp_ns"] == 3*NS)]
    report = analyze(records, manifest())
    assert report["metrics"]["tracking"]["pair_counts"]["truth_gap"] == 1
    assert not report["passed"]


def test_nonfinite_positions_are_invalid():
    records = basic()
    next(r for r in records if r["kind"] == "estimate")["x"] = None
    report = analyze(records, manifest())
    assert report["metrics"]["estimation"]["rmse_m"] is None
    assert report["metrics"]["tracking"]["rmse_m"] == pytest.approx(1)


def test_raw_reference_tampering_rejected():
    records = basic()
    next(r for r in records if r["kind"] == "reference")["x"] = 42
    report = analyze(records, manifest())
    assert report["metrics"]["tracking"]["rmse_m"] is None
    assert report["streams"]["reference"]["issues"]["raw_reference_mismatch"] == 1


@pytest.mark.parametrize("raw", ["{", "[]", '{"stamp_sec": 1.0000000001}', '{"status":"unknown"}'])
def test_malformed_telemetry_is_explicit(raw):
    assert reference_record(raw)["kind"] == "invalid"


def test_stopped_telemetry_never_used_as_reference():
    records = basic() + [reference_record('{"status":"stopped","v_cmd":0.0}')]
    report = analyze(records, manifest())
    assert report["passed"]
    assert report["stopped_telemetry_received"] == 1


def test_no_fitted_origin():
    records = basic()
    next(r for r in records if r["kind"] == "truth")["x"] = 0.5
    report = analyze(records, manifest())
    assert "truth_initial_origin_unverified" in report["metrics"]["tracking"]["failures"]
    assert not report["passed"]


def test_incomplete_capture_with_good_data_not_success():
    m = manifest()
    m["capture_status"] = "incomplete"
    assert not analyze(basic(), m)["passed"]


def test_missing_clock_never_falls_back_to_receipt_time():
    records = [r for r in basic() if r["kind"] != "clock"]
    assert not analyze(records, manifest())["passed"]


def test_sparse_burst_does_not_pass_pair_fraction():
    records = [r for r in basic() if r["kind"] != "reference"]
    records.extend([ref(t, t-1) for t in [2, 2.1, 2.2]])
    report = analyze(records, manifest())
    metric = report["metrics"]["tracking"]
    assert metric["observed_pair_coverage"] == 1
    assert "insufficient_time_span" in metric["failures"]
    assert "paired_sample_gap" in metric["failures"]
    assert metric["rmse_m"] is None


def test_cli_report_readback_and_hash(tmp_path):
    records = tmp_path / "records.jsonl"
    m = tmp_path / "manifest.json"
    records.write_text("".join(json.dumps(r)+"\n" for r in basic()))
    m.write_text(json.dumps(manifest()))
    report = read_report(records, m)
    assert report["passed"] and len(report["records_sha256"]) == 64


def test_raw_non_numeric_fields_fail():
    for raw in [
        '{"stamp_sec":true,"timestamp_sec":0,"x_ref":1,"y_ref":0}',
        '{"stamp_sec":1,"timestamp_sec":0,"x_ref":"1","y_ref":0}',
    ]:
        assert reference_record(raw)["kind"] == "invalid"


def test_positive_stamp_preserves_decimal_precision():
    record = reference_record('{"stamp_sec":123.123456,"timestamp_sec":1.0,"x_ref":0,"y_ref":0}')
    assert record["stamp_ns"] == 123123456000


def test_invalid_reference_does_not_invalidate_independent_estimation():
    report = analyze(basic()+[reference_record("{}")], manifest())
    assert report["metrics"]["estimation"]["rmse_m"] == 0
    assert report["metrics"]["tracking"]["rmse_m"] is None


def test_large_finite_errors_do_not_overflow_squaring():
    records = basic()
    for record in records:
        if record["kind"] == "reference":
            raw = json.loads(record["raw"])
            raw["x_ref"] = 1e200
            record.update(reference_record(json.dumps(raw)))
    report = analyze(records, manifest())
    assert report["passed"]
    assert report["metrics"]["tracking"]["rmse_m"] == pytest.approx(1e200)


def test_truth_bracket_outside_clock_support_is_rejected():
    records = [r for r in basic() if not (
        r["kind"] == "truth" and r["stamp_ns"] == 4*NS)]
    records = [r for r in records if r["kind"] != "clock"] + [
        clock(1), clock(2), clock(3), clock(4)]
    report = analyze(records, manifest())
    assert report["truth_outside_observed_clock"] == 1
    assert report["metrics"]["tracking"]["pair_counts"]["outside_truth_support"] == 1
    assert not report["passed"]


def test_module_cli_replays_and_refuses_overwrite(tmp_path):
    records = tmp_path / "records.jsonl"
    m = tmp_path / "manifest.json"
    out = tmp_path / "new-report.json"
    records.write_text("".join(json.dumps(r)+"\n" for r in basic()))
    m.write_text(json.dumps(manifest()))
    cmd = [sys.executable, "-m", "ros2_amr_nmpc_telemetry.timed_benchmark",
           "--records", str(records), "--manifest", str(m), "--output", str(out)]
    subprocess.run(cmd, check=True, capture_output=True)
    assert json.loads(out.read_text()) == read_report(records, m)
    existing = out.read_bytes()
    replay = subprocess.run(cmd, check=False, capture_output=True)
    assert replay.returncode != 0
    assert out.read_bytes() == existing


@pytest.mark.parametrize("duration,expected", [(10, (10*NS, 90, 100)), (30, (30*NS, 180, 300))])
def test_capture_protocol_duration(duration, expected):
    from ros2_amr_nmpc_telemetry.timed_capture_protocol import capture_protocol
    assert capture_protocol(duration) == expected


@pytest.mark.parametrize("duration", [0, -1, 9, 11, 29, 31, 30.0, True, "30", None])
def test_capture_protocol_rejects_unapproved_duration(duration):
    from ros2_amr_nmpc_telemetry.timed_capture_protocol import capture_protocol
    with pytest.raises(ValueError):
        capture_protocol(duration)


def test_cancellation_latches_first_signal_and_does_not_interrupt_cleanup():
    import signal
    from ros2_amr_nmpc_telemetry.timed_capture_protocol import CaptureCancellation
    cancel = CaptureCancellation()
    cancel.check()
    assert cancel.requested is None
    cancel.request(signal.SIGTERM)
    cancel.request(signal.SIGINT)
    assert cancel.requested == signal.SIGTERM
    with pytest.raises(RuntimeError, match="cancelled by signal"):
        cancel.check()


def test_cleanup_terminates_only_owned_session():
    from ros2_amr_nmpc_telemetry.timed_capture_protocol import cleanup, group_alive
    # Harmless independent OS processes; no ROS, hardware, or motion.
    owned = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"],
                             start_new_session=True, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
    other = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(60)"],
                             start_new_session=True, stdout=subprocess.DEVNULL,
                             stderr=subprocess.DEVNULL)
    try:
        assert cleanup(owned)
        assert owned.poll() is not None and not group_alive(owned.pid)
        assert other.poll() is None and group_alive(other.pid)
        assert cleanup(owned)
        assert cleanup(None)
    finally:
        cleanup(owned)
        cleanup(other)


@pytest.mark.parametrize("duration", [10, 30])
def test_full_predeclared_window_and_truncated_capture(duration):
    from ros2_amr_nmpc_telemetry.timed_capture_protocol import capture_protocol
    window_ns, _, min_pairs = capture_protocol(duration)
    start = 2 * NS
    m = manifest(window_start_ns=start, window_end_ns=start+window_ns,
                 max_truth_gap_ns=80_000_000, max_query_gap_ns=250_000_000,
                 min_pairs=min_pairs, min_coverage=0.90)
    records = [clock(1), pose("truth", 1, 0), pose("estimate", 1, 0)]
    for tick in range(duration*20+1):
        t = 2 + tick/20
        records.extend((clock(t), pose("truth", t, 0), pose("estimate", t, 0), ref(t, 0)))
    complete = analyze(records, m)
    assert complete["passed"]
    for metric in complete["metrics"].values():
        assert metric["paired"] == duration*20+1
        assert metric["paired_time_span_fraction"] == 1
        assert metric["rmse_m"] == 0
    # Keep clock support but remove all late measurement samples.
    truncated = records[:(len(records)//2)] + [clock(2 + duration)]
    incomplete = analyze(truncated, m)
    assert not incomplete["passed"]
    for metric in incomplete["metrics"].values():
        assert "insufficient_time_span" in metric["failures"]
        assert metric["rmse_m"] is None
