#!/usr/bin/env python3
"""Reconstruct the exact readiness prefix and check ordering independently."""
import argparse
import json
from pathlib import Path

from ros2_amr_nmpc_telemetry.benchmark_readiness import Readiness


def verify(directory):
    decision = json.loads((directory / "readiness-decision.json").read_text())
    outcome = json.loads((directory / "readiness-outcome.json").read_text())
    rows = [json.loads(line) for line in (directory / "records.jsonl").read_bytes().splitlines()]
    if not decision:
        return {"proved": False, "reason": "no readiness snapshot"}
    count = decision["record_count"]
    if type(count) is not int or not 0 <= count <= len(rows):
        raise ValueError("invalid readiness record prefix")
    readiness = Readiness()
    for row in rows[:count]:
        readiness.observe(row)
    reconstructed = readiness.snapshot(decision["graph_counts"], decision["matched_publisher_counts"],
                                        decision["controller_graph_counts"])
    # Measurement failure does not invalidate a successfully proved pre-arm
    # decision. Presence of graph counts is checked by reconstructed gate but
    # cannot be re-observed offline, only verified as recorded.
    first_ref = next((r["stamp_ns"] for r in rows if r.get("kind") == "reference"
                      and type(r.get("stamp_ns")) is int and r["stamp_ns"] > 0), None)
    proof = (reconstructed == decision and decision["passed"] and outcome["controller_started"]
             and first_ref is not None and first_ref == outcome["first_reference_ns"]
             and first_ref > decision["streams"]["clock"]["last_ns"])
    return {"proved": bool(proof), "prefix_reconstructed": reconstructed == decision,
            "prearm_passed": decision["passed"], "first_reference_ns": first_ref,
            "decision_record_count": count, "prearm_common_start_ns": decision["common_start_ns"],
            "prearm_common_end_ns": decision["common_end_ns"],
            "prearm_last_clock_ns": decision["streams"]["clock"]["last_ns"],
            "outcome_failure": outcome["failure"],
            "both_owned_cleanup": outcome["plant_cleanup"] and outcome["controller_cleanup"]}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    args = p.parse_args()
    result = verify(args.directory)
    with (args.directory / "readiness-verification.json").open("x") as f:
        json.dump(result, f, indent=2)
        f.write("\n")
    print(json.dumps(result, indent=2))
    return 0 if result["proved"] and result["both_owned_cleanup"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
