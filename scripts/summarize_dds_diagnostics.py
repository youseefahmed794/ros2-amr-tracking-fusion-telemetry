#!/usr/bin/env python3
"""Validate bounded DDS callback evidence without inferring wire event times."""
import argparse
import csv
import json
from pathlib import Path
try:
    from .summarize_startup_diagnostics import read_sparse
except ImportError:  # direct script entry point
    from summarize_startup_diagnostics import read_sparse


def read_controller_dds(path):
    lines = path.read_text().splitlines()
    if not lines or not lines[-1].startswith("# dropped_events="):
        raise ValueError("missing controller DDS termination marker")
    rows = list(csv.DictReader(lines[:-1]))
    dropped = int(lines[-1].split("=", 1)[1])
    if len(rows) > 128 or dropped < 0:
        raise ValueError("invalid controller DDS trace bound")
    times = [int(r["steady_ns"]) for r in rows]
    if any(t <= 0 for t in times) or times != sorted(times):
        raise ValueError("invalid steady event sequence")
    return rows, dropped


def summarize(directory):
    cp = directory / "controller-dds.csv"
    ep = directory / "ekf-dds.json"
    missing = [p.name for p in (cp, ep) if not p.is_file()]
    ctrl, cd = read_controller_dds(cp) if cp.is_file() else ([], None)
    ekf_json = read_sparse(ep) if ep.is_file() else {"events": [], "dropped_transitions": None}
    ekf = ekf_json["events"]
    matches_ctrl = [r for r in ctrl if r["event"] == "subscription_matched_callback"]
    matches_ekf = [r for r in ekf if r["channel"] == "publisher_matched_callback"]
    first_rx = next((r for r in ctrl if r["event"] == "first_odom_callback_entry"), None)
    first_pub = next((r for r in ekf if r["channel"] == "first_publication_snapshot"), None)
    first_positive_ctrl = next((r for r in matches_ctrl if int(r["current_count"]) > 0), None)
    first_positive_ekf = next((r for r in matches_ekf if r["current_count"] > 0), None)
    complete = (not missing and cd == 0 and ekf_json["dropped_transitions"] == 0
                and all(x is not None for x in
                        (first_rx, first_pub, first_positive_ctrl, first_positive_ekf)))
    return {
        "complete": complete, "missing_files": missing,
        "controller_dropped_events": cd, "ekf_dropped_transitions": ekf_json["dropped_transitions"],
        "controller_first_receive_entry": first_rx,
        "controller_first_positive_match_callback": first_positive_ctrl,
        "ekf_first_positive_match_callback": first_positive_ekf,
        "ekf_first_post_publish_count": first_pub,
        "controller_match_callbacks": matches_ctrl,
        "ekf_match_callbacks": matches_ekf,
        "note": "RMW callback payloads are aggregate match status; execution timestamps are not exact "
                "DDS wire event timestamps. Publisher count is not controller identity. "
                "ROS times may not yet be initialized and are kept distinct from monotonic observations."
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    out = summarize(args.directory)
    with (args.directory / "dds-summary.json").open("x") as stream:
        json.dump(out, stream, indent=2)
        stream.write("\n")
    print(json.dumps(out, indent=2))
    return 0 if out["complete"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
