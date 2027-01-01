#!/usr/bin/env python3
"""Check observed reference scheduling on the original raw records, no edits."""
import argparse
import json
import math
from pathlib import Path


def verify(rows):
    refs = [r for r in rows if r.get("kind") == "reference"]
    if not refs:
        return {"passed": False, "reason": "no observed active reference"}
    first = refs[0]
    epoch = first.get("stamp_ns")
    elapsed = first.get("elapsed_sec")
    # The controller emits both fields with six fractional decimal places.
    # No inference of a lost first reference or clock alignment is permitted.
    if (type(epoch) is not int or epoch <= 0 or elapsed != 0 or
            not math.isfinite(first.get("x", math.nan)) or not math.isfinite(first.get("y", math.nan)) or
            math.hypot(first["x"], first["y"]) > 1e-6):
        return {"passed": False, "reason": "first observed active reference not proved phase zero",
                "first_reference": first}
    violations = []
    for i, r in enumerate(refs):
        stamp, phase = r.get("stamp_ns"), r.get("elapsed_sec")
        if (type(stamp) is not int or stamp < epoch or not isinstance(phase, (int, float))
                or not math.isfinite(phase) or phase < 0
                or abs(round(phase*1e9)-(stamp-epoch)) > 2000):
            violations.append(i)
    return {"passed": not violations, "first_reference_ns": epoch,
            "first_elapsed_sec": elapsed, "first_reference_xy_m": [first["x"], first["y"]],
            "observed_reference_count": len(refs), "phase_violation_count": len(violations),
            "phase_violation_indices": violations,
            "stamp_phase_tolerance_ns": 2000,
            "note": "Observed active references share the fixed epoch; no claim about unobserved ticks."}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    args = p.parse_args()
    rows = [json.loads(l) for l in (args.directory / "records.jsonl").read_bytes().splitlines()]
    result = verify(rows)
    with (args.directory / "reference-epoch-verification.json").open("x") as output:
        json.dump(result, output, indent=2, allow_nan=False)
        output.write("\n")
    print(json.dumps(result, indent=2))
    return 0 if result["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
