# Time-paired Gazebo XY benchmark (new capture only)

This is a measurement addition for the headless civilian differential-drive simulator, not a controller, estimator, plant or gain change. It does not reprocess or certify the older video or historical accuracy values. One bounded nominal run does not establish robustness, repeatability or real-robot performance.

## What is measured

| Quantity | Exact data used | Stamp |
| --- | --- | --- |
| Tracking XY error | actual C++ controller JSON `x_ref/y_ref` versus interpolated `/ground_truth` | `stamp_sec`, emitted with six fractional decimals; convert using decimal arithmetic |
| Estimation XY error | raw `/odometry/filtered` XY versus interpolated `/ground_truth` | its header stamp, i.e. the EKF prediction/publication tick, not the individual sensor acquisition time |
| Ground truth | `/ground_truth` Odometry | its header stamp |

For each observed reference or estimate, separately, the analyzer computes the Euclidean XY error from truth at that same time. Truth inside the observed clock epoch is linearly interpolated between neighboring source stamps only when the bracket is no more than 80 ms wide, or used directly on an exact stamp. RMSE is the square root of the mean squared paired position error (equal weight per accepted sample, not a time-integral metric). It does not compare the sampled trajectory to its nearest point, align origins by fitting, extrapolate, or use subscriber receipt times. The controller's cached `x/y` and `tracking_error_m` are ignored. The RViz reference path has a shared publication stamp and is not a time series.

The inspected Gazebo launch explicitly uses simulated ROS time and spawns the robot at zero X/Y/yaw (only Z offset). The Gazebo odometry publisher requests `odom/base_link`, as does the filter; the C++ reference is computed in the filtered odometry coordinate convention (the String message itself has no frame field). The run fails if either raw odometry stream's frame fields disagree, or the first captured truth/estimate XY lies outside a predeclared 0.10 m origin radius. This is a check of the expected frame/origin contract; no pose transformation is inferred from data.

The window is fixed at the first captured positive active C++ telemetry tick plus 10 simulated seconds. Startup before this tick is separately counted, and the first reference elapsed time is retained; no arbitrary warm-up exclusion or selection based on error. The recorder waits for an extra 0.20 simulated seconds for trailing truth, with a 90-second wall limit. One publisher is required for each source and the recorder checks its isolated domain before spawning the simulator. It requires successful owned process-group cleanup.

## Evidence-quality gates

- A positive integer source stamp and finite XY, correct frames, and monotonic ordering per stream. Zero stamps before first positive stamp are counted and discarded; duplicate or backward data stamps, malformed data, frame mismatch, or a clock reset invalidate the relevant metric (truth and clock affect both). The analyzer rejects reset ambiguity instead of concatenating epochs. Repeated clock stamps are counted, not treated as unique time. Stopped telemetry has no reference and is counted separately.
- Each metric needs at least 100 matched pairs, at least 90% of observed valid queries paired, at least 90% of the declared time span covered, and no gap greater than 250 ms between paired query samples (including window boundaries). No extrapolation or bridging a truth bracket greater than 80 ms.
- The report includes received and accepted counts, exact/interpolated/rejected pair counts, before/after-window samples, observed source gaps and paired time coverage. ROS messages have no packet sequence in this capture; observed pairing coverage is not the fraction of all messages that Gazebo or DDS generated. Unobserved packet loss cannot be inferred exactly; low coverage or excessive gaps fail the gate. No numeric RMSE is emitted for a failed metric. The capture and report are separate from the archived results.

The synthetic fixture in `test/test_timed_benchmark.py` deliberately places truth at the figure-eight point for t=4 while the actual reference corresponds to t=6. The nearest-path distance at that sample is zero, although its timed error is about 1.2437 m. A second delayed sample verifies the aggregate RMSE independently. An independently matching filtered pose has zero estimation error. These are known fixture values, not measured Gazebo performance.

## Reproduce

Only in a dedicated disposable simulation environment with no physical robot, and no other ROS or Gazebo users on the domain/partition. The workflow uses a fresh public GitHub-hosted runner, ROS 2 Jazzy and Gazebo Harmonic via `ros-jazzy-ros-gz`. On a configured Jazzy workspace with the repository built and sourced, run from its root:

```bash
python3 -m pytest -q test/test_timed_benchmark.py
export ROS_DOMAIN_ID=171 ROS_LOCALHOST_ONLY=1 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=amr-timed-local-unique
python3 scripts/capture_timed_gazebo.py --simulation-only \
  --revision "$(git rev-parse HEAD)" --output /tmp/amr-timed-new
python3 -m ros2_amr_nmpc_telemetry.timed_benchmark \
  --records /tmp/amr-timed-new/records.jsonl \
  --manifest /tmp/amr-timed-new/manifest.json \
  --output /tmp/amr-timed-new/replayed-report.json
cmp /tmp/amr-timed-new/report.json /tmp/amr-timed-new/replayed-report.json
```

Use a new output directory and report path each time. The runner retains raw measurement JSONL, a manifest including source commit, window/gates and cleanup status, a launch log and the report with SHA-256s of raw input and manifest. Offline replay must reproduce the same report byte-for-byte. The GitHub workflow uploads these files as an artifact even if a gate fails; failure is not a new accuracy result.

## Recorded nominal simulation (2027-01-01)

The new nominal 10 s simulated capture in [CI run 53129475932](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/actions/runs/53129475932), introduced by [PR #7](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/pull/7), measured **0.096956296 m (9.70 cm) tracking XY RMSE** (251/251 observed reference queries paired, 99.7% time-span coverage) and **0.033458353 m (3.35 cm) estimation XY RMSE** (497/497 observed EKF queries paired, 99.2% time-span coverage). Observed pairing is not DDS delivery rate. This is one nominal simulation, not a remeasurement of the December recording, a comparative improvement, or evidence of hardware accuracy.

| Measure | Result |
| --- | --- |
| Declared ROS simulation window | 0.064–10.064 s |
| Reference pairing | 22 exact, 229 interpolated; max paired gap 41 ms |
| EKF pairing | 497 exact, 0 interpolated; max paired gap 76 ms |
| Ground truth | 513 records; max source gap 20 ms |
| Origin, source and cleanup gates | All passed; no invalid/reset/frame issue counters |

The [raw evidence artifact](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/actions/runs/53129475932/artifacts/18397616719) contains the capture and byte-identical replay, manifest and launch logs. Independent direct recomputation agreed within 1e-12 m. The matched seven-file implementation was merged as `e3f90a5a86a7abbcfc357ed94b7da7415a31a0bf`; [post-merge CI](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/actions/runs/53140288966) also passed the standard ROS regression suite. The post-merge regression is not a second Gazebo capture.
