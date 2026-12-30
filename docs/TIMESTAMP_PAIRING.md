# Scoring a Gazebo run by simulation time

The host probe collects a 20 s interval before the existing command-loss test. Tracking
uses the C++ reference coordinates at the absolute ROS time `stamp_sec`. The separate
`timestamp_sec` describes elapsed trajectory time. Estimation uses the timestamp on each
filtered odometry message. Both comparisons use XY in metres in the simulation odometry
frame. The pose in the controller JSON can be older than its reference. It is excluded
from the estimation score.

Each series must have strictly increasing, nonnegative stamps and finite coordinates.
The probe checks `odom` and `base_link` on odometry, and rejects clock reversal.
Truth is interpolated linearly between adjacent samples at most 100 ms apart. An exact
match needs no interpolation. Extrapolation is disabled. Stop packets have no reference.
The C++ timestamp has microsecond precision, even after conversion to integer ns.
The score is the square root of the mean squared Euclidean XY distance over paired
samples. It gives each sample equal weight, so rate changes can affect the score.

The initial diagnostics require over 100 pairs, at least 95% of received in-window samples
paired, and no uncovered interval over 0.5 s including the window edges, separately for
both streams. These are review thresholds for this simulation. Pair coverage alone cannot
detect every missing message. Report the counts, spacing and exclusions with RMSE.
Only tracking is checked against the existing `--max-rmse` criterion. The pre-injection
window is half-open. A short wall-time drain collects late messages without expanding it.

## Reproduce the timing fixture

From the checkout root with Python 3, run

```bash
python3 -m unittest discover -s test -p 'test_timestamp_pairing.py' -v
```

The synthetic line has speed 1 m/s, truth every 20 ms, and references every 40 ms starting
at 10 ms. Delaying truth delivery by 25 ms makes the last available position 30 ms old
on the 499 references with a previous arrival. That rule gives 0.03 m of apparent RMSE.
Time interpolation scores all 500 references with residual below 1e-13 m. This fixture
tests timing logic only. It cannot recover or validate the earlier Gazebo recording.

## Replay a new host report without ROS

After a fresh, isolated Gazebo probe run, replay the embedded pre-fault input in a separate
process. The full host probe starts a simulation and deliberately pauses its controller.
Use only an isolated ROS domain and Gazebo partition with no physical robot attached.
Historical reports lack these timestamped streams.

```bash
python3 - path/to/new-report.json <<'PY'
import json, sys
from ros2_amr_nmpc_telemetry.timestamp_pairing import check_coverage, score_window
with open(sys.argv[1], encoding="utf-8") as f:
    report = json.load(f)
trace = report["pairing_input"]
scores = score_window(**trace)
if scores != report["pairing"]:
    raise SystemExit("Stored scores differ from replay")
check_coverage(scores, trace["start_ns"], trace["end_ns"])
print(json.dumps(scores, indent=2, allow_nan=False))
PY
```

A matching replay checks the arithmetic on the recorded inputs. Sensor calibration,
the physical interpretation of the frames, the controller and hardware reliability
need separate evidence. The historical simulation figures remain provisional.
