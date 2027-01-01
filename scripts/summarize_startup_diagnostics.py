#!/usr/bin/env python3
"""Validate and summarize bounded diagnostic traces; no control or mutation."""
import argparse
import csv
import json
from pathlib import Path


def read_sparse(path):
    data = json.loads(path.read_text())
    events = data["events"]
    dropped = data["dropped_transitions"]
    if len(events) > 128 or type(dropped) is not int or dropped < 0:
        raise ValueError(f"invalid bounded trace {path.name}")
    times = [e["monotonic_ns"] for e in events]
    if any(type(t) is not int or t <= 0 for t in times) or times != sorted(times):
        raise ValueError(f"invalid monotonic event sequence {path.name}")
    return data


def read_controller(path):
    lines = path.read_text().splitlines()
    if not lines or not lines[-1].startswith("# dropped_transitions="):
        raise ValueError("controller trace missing termination marker")
    rows = list(csv.DictReader(lines[:-1]))
    dropped = int(lines[-1].split("=", 1)[1])
    if len(rows) > 128 or dropped < 0:
        raise ValueError("invalid controller bound")
    times = [int(r["steady_ns"]) for r in rows]
    if any(t <= 0 for t in times) or times != sorted(times):
        raise ValueError("invalid controller steady event sequence")
    return {"events": rows, "dropped_transitions": dropped}


def summarize(directory):
    names = {"observer": "observer-startup.json", "controller": "controller-startup.csv",
             "ekf": "ekf-startup.json", "watchdog": "watchdog-startup.json"}
    traces = {}
    missing = []
    for key, name in names.items():
        p = directory / name
        if not p.is_file():
            missing.append(name)
            continue
        traces[key] = read_controller(p) if key == "controller" else read_sparse(p)
    # Never fill a missing source milestone from recorder receipt times.
    selected = {}
    query = {
        "controller_first_accepted": ("controller", "1", "odom_accepted"),
        "controller_first_active": ("controller", "2", "active"),
        "ekf_first_published": ("ekf", "publish_state", "filtered_published"),
        "observer_first_clock": ("observer", "clock_first", "first_received"),
        "observer_first_truth": ("observer", "truth", "first_received"),
        "observer_first_estimate": ("observer", "estimate", "first_received"),
        "observer_first_active": ("observer", "controller_telemetry", "reference"),
        "watchdog_first_nonzero": ("watchdog", "receipt", "accepted_nonzero"),
    }
    for label, (trace, channel, reason) in query.items():
        selected[label] = next((e for e in traces.get(trace, {}).get("events", [])
                                if str(e["channel"]) == channel and e["reason"] == reason), None)
    missing_milestones = [name for name, event in selected.items() if event is None]
    return {"complete_files": not missing, "missing_files": missing,
            "missing_milestones": missing_milestones,
            "trace_counts": {k: len(v["events"]) for k, v in traces.items()},
            "dropped_transitions": {k: v["dropped_transitions"] for k, v in traces.items()},
            "milestones": selected,
            "note": "Separate ROS source/acceptance stamps and process-local steady/monotonic observations; "
                    "graph presence is polled at 5 Hz, not exact discovery time. Missing milestones stay null."}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    out = summarize(args.directory)
    with (args.directory / "startup-summary.json").open("x") as stream:
        json.dump(out, stream, indent=2)
        stream.write("\n")
    print(json.dumps(out, indent=2))
    return 0 if (out["complete_files"] and not out["missing_milestones"]
                 and not any(out["dropped_transitions"].values())) else 1


if __name__ == "__main__":
    raise SystemExit(main())
