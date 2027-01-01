# ROS2 AMR Trajectory Tracking, Sensor Fusion & Telemetry

I use this project to study trajectory tracking and wheel/IMU sensor fusion for a differential-drive AMR. It combines a C++17 controller, a Python estimator, a numerical plant, and read-only WebSocket telemetry. The reference is a figure-eight trajectory; this is not a navigation stack.

The controller uses a **Lyapunov-style nonlinear tracking law with integral action**, command saturation, and a linear acceleration limit. There is no NMPC optimizer or online gain adaptation. The historical ROS package and Python module name remains `ros2_amr_nmpc_telemetry` for compatibility; the repository name describes the implemented capabilities.

## Start here: recorded simulation and evidence

- **Latest merged-main software verification (2027-01-01):** [CI run 53152479288](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/actions/runs/53152479288), commit `1ae94642d608f54ad42160697753bd5c99ddf27e`, completed the ROS 2 Jazzy build, reported 140 colcon test entries with zero errors, failures or skips, and completed the paired offline audit/archive checks. These are software tests and saved-evidence checks, not 140 independent experiments or a new Gazebo tracking-accuracy result.
- **Historical first timestamp-paired Gazebo capture:** The new nominal 10 s simulated capture in [CI run 53129475932](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/actions/runs/53129475932), introduced by [PR #7](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/pull/7), measured **0.096956296 m (9.70 cm) tracking XY RMSE** (251/251 observed reference queries paired, 99.7% time-span coverage) and **0.033458353 m (3.35 cm) estimation XY RMSE** (497/497 observed EKF queries paired, 99.2% time-span coverage). Observed pairing is not DDS delivery rate. This is one nominal simulation, not a remeasurement of the December recording, a comparative improvement, or evidence of hardware accuracy.
- **Three nominal staged 30 s simulations:** [PR #15](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/pull/15) and [CI run 53151272955](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/actions/runs/53151272955) passed all strict gates. Tracking XY RMSE was **8.51 / 5.61 / 7.37 cm** (per-run mean 7.16 cm); EKF estimation XY RMSE was **6.58 / 2.43 / 5.10 cm** (mean 4.70 cm). Peak tracking errors were approximately 27 cm. The observed first active phase was zero with no observed phase violations; every observed in-window query was paired, which is not a packet-delivery rate. [Protocol, full per-run evidence, hashes and historical adverse attempts](docs/FIXED_EPOCH_30S_REPETITIONS.md). These are separately initialized, nominal-only, headless simulations, not controlled simulator seeds, a causal comparison, general reliability, or hardware validation.
- [Watch the uncut 97-second December Gazebo + RViz simulation](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/releases/tag/demo-gazebo-tracking-2026-12). Tracking and estimation RMSE for the recording and matched Gazebo runs are provisional pending timestamp-pairing revalidation. No physical robot was used.
- [Read the 120-trial numerical controller comparison](docs/experiments_bias_v3/REPORT.md) and [gyro-bias report](docs/GYRO_BIAS_RESULTS.md). The published evidence includes 3,000 stateful C++/Python controller comparisons and explicitly reports adverse slip results.
- [Read the December integration review](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/pull/3) and [offline report-integrity follow-up](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/pull/4) for the 560-trial twin study and Gazebo changes. These are simulation and software-verification studies only; no hardware performance is established.

## Implemented system

| Node | Inputs | Outputs / role |
|---|---|---|
| `ekf_localization_node` | `/wheel_odom` (Odometry), `/imu/data` (Imu) | `/odometry/filtered` (Odometry), `/localization/gyro_bias` (String JSON) |
| `adaptive_controller_cpp_node` (default) | `/odometry/filtered` | `/cmd_vel` (Twist), `/controller/telemetry_json` (String) |
| `telemetry_bridge_node` | `/controller/telemetry_json` | WebSocket snapshots at `ws://127.0.0.1:8765` |
| `adaptive_controller_node` (alternative) | `/odometry/filtered` | `/cmd_vel`, built-in WebSocket server |
| `simulator_node` | `/cmd_vel` | wheel odometry, IMU, `/ground_truth`, `/joint_states`, `/simulation/status` |
| `visualization_node` | ground truth, filtered odometry | `/simulation/true_path`, `/simulation/estimated_path`, `/simulation/reference_path`, display TF |
| `command_watchdog_node` (Gazebo only) | `/cmd_vel` | `/gazebo/cmd_vel`, zero on command receipt timeout |

Exactly one controller is launched. The C++ default requests 100 Hz. The Gazebo launch overrides this to 25 Hz. Python and the EKF request 50 Hz, and telemetry requests 20 Hz. Measured execution rates do not establish hard real-time guarantees.

The six-state wheel–IMU velocity/gyro-bias EKF with a conservative consider-pose update tracks `[x, y, yaw, v, omega, gyro_bias]`. Wheel yaw rate observes `omega`, and the gyro observes `omega + gyro_bias`. The consider-style measurement update learns rates and bias while pose propagates kinematically. It does not use absolute pose, IMU orientation, or ground truth. Bias estimation depends on an unbiased, correctly scaled wheel yaw rate without slip. See [filter assumptions and equations](docs/GYRO_BIAS.md).

Filtered odometry uses `odom` and child `base_link`. Simulation paths use `odom`. The visualization node broadcasts ground-truth `odom → base_footprint` for display, and robot-state publishing supplies `base_footprint → base_link` and wheel/caster transforms. This display TF is not estimated localization. The closed-loop-only launch supplies no TF broadcaster or plant. There is no `map` frame or map localization.

Both controllers reject invalid/stale state, reset control memory on stops, and bound commands. Source timestamp ordering/freshness checks complement receipt timeouts. These checks cannot stop a robot if its controller or driver dies; a real driver needs its own timeout. The Gazebo ROS command gate also cannot protect against its own death or bridge failure.

## Environment and dependencies

Local preparation used ROS 2 Jazzy, Python 3.12.3, GCC 13.3.0, CMake 3.28.3, NumPy 1.26.4, Matplotlib 3.6.3, pytest 7.4.4, PyYAML 6.0.1, and WebSockets 14.2. The installed ROS versions are rclcpp 28.1.22, rclpy 7.1.12, rmw_fastrtps_cpp 8.4.4, robot_state_publisher 3.3.4, and rviz2 14.1.24. These describe the inspected environment, not minimum supported versions. Humble and other dependency combinations have not been verified in this preparation.

`package.xml` declares the core ROS/runtime/test dependencies. Matplotlib is needed for experiment reports. Optional Gazebo support requires `ros-jazzy-ros-gz` and the matching Gazebo Harmonic installation. Clean-system provisioning has not been verified. On a configured Jazzy machine, the intended dependency setup is:

```bash
source /opt/ros/jazzy/setup.bash
sudo apt install python3-colcon-common-extensions python3-rosdep python3-matplotlib
# If rosdep has not been initialized: sudo rosdep init
rosdep update
rosdep install --from-paths . --ignore-src -r -y --rosdistro jazzy
```

Run commands below from the repository root. Use an unused ROS domain without a physical robot attached; these tests publish motion commands.

## Build, launch, and test

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=193 ROS_LOG_DIR=/tmp/amr-ros-logs OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/tmp/amr-mpl
colcon build --base-paths . --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select ros2_amr_nmpc_telemetry --return-code-on-test-failure
colcon test-result --verbose

# Numerical plant + EKF + C++ controller + telemetry + paths
ros2 launch ros2_amr_nmpc_telemetry amr_simulation.launch.py controller:=cpp
# Stop the first launch before running the alternative:
ros2 launch ros2_amr_nmpc_telemetry amr_simulation.launch.py controller:=python
# Add rviz:=true on a graphical host; seed:=42 and scenario:=slip are examples.
```

The numerical simulator uses wall time and does not publish `/clock`. For external sensor publishers and a driver consuming `/cmd_vel`, use `amr_closed_loop.launch.py` instead. The reference epoch starts once at the first active control tick that passes the existing state-freshness and dt guards (not constructor time); it is not rebased on stops or recovery. A clock regression before that epoch stops rather than emitting a negative reference phase. The reference is `x=3 sin(0.25t)`, `y=3 sin(0.25t) cos(0.25t)`. This launch is not a hardware deployment procedure.

```bash
# After building and sourcing install/setup.bash; stop other launches first.
python3 scripts/simulation_smoke_test.py --controller cpp --scenario nominal --output /tmp/amr-nominal.json
python3 scripts/hybrid_smoke_test.py --controller cpp --output /tmp/amr-websocket.json
scripts/validate_runtime.sh /tmp/amr-runtime-new
```

The full runtime script covers both WebSocket backends and six sensor/command fault scenarios per controller. Unit tests cover control limits, filter covariance/bias behavior, freshness, assets, ROS node behavior, and 3,000 stateful C++/Python control comparisons. Passing the mathematical comparison alone does not validate ROS scheduling. [Preparation checks](docs/PREPARATION.md) separate current execution from historical evidence and unavailable checks.

Telemetry contains estimated pose, reference pose, commands, elapsed time, and estimated tracking error. This error is not ground-truth accuracy. The service binds to loopback by default and implements no authentication, TLS, or inbound motion control.

## Saved results and reproduction

The [latest 120-trial matrix](docs/experiments_bias_v3/REPORT.md) contains three controller configurations, eight scenarios, and five paired seeds, with 30 s per trial. Integral tracking has mean true-pose RMSE **0.1307 m nominal**, **0.1508 m under load**, and **1.0527 m under slip**. Without integral action the corresponding nominal/load values are 0.1195/0.1406 m: integral action is worse in those saved configurations. The fixed 0.6 s time-preview Pure Pursuit baseline is unoptimized; these results do not rank controller families.

![Latest saved trial matrix](docs/experiments_bias_v3/comparison.png)

The [gyro-bias report](docs/GYRO_BIAS_RESULTS.md) retains paired 240 s trials, regressions, and rejected prototype results. Nominal mean true error over the last 30 s improved from 2.3168 to 0.1838 m under the wheel-model assumptions, while transient-slip tail error worsened from 2.5417 to 2.7517 m. Low estimated error can coexist with several metres of true error. The simpler zero-bias benchmark also regressed from 0.0813 to 0.2174 m true tracking RMSE. Models, seeds, per-trial CSVs, summaries, and representative traces are retained; large full offline trace archives are omitted as described in [evidence notes](docs/EVIDENCE.md).

These are historical saved results unless explicitly marked rerun in the preparation record. They are numerical simulation results, not hardware validation or measured C++ versus Python scheduling comparisons.

```bash
# From repository root; new output directories preserve the saved evidence.
OPENBLAS_NUM_THREADS=1 python3 scripts/run_experiments.py --output-dir /tmp/amr-experiments-new
OPENBLAS_NUM_THREADS=1 python3 scripts/validate_gyro_bias.py --output /tmp/amr-bias-new
python3 scripts/standalone_benchmark_colab.py --seed 42 --output-dir /tmp/amr-benchmark-new
# Requires built/sourced ROS installation; runs the C++ numerical pipeline:
python3 scripts/long_localization_check.py --duration 240 --seed 42 --output /tmp/amr-long-new.json
```

## Offline slip-aware twin audit and multi-trajectory generalization study

The ROS-independent `AMRDigitalTwin` rejects duplicate/out-of-order timestamps,
and its replay aligns truth, EKF pose, and reference to sensor acquisition time.
It remains an offline simulation mirror; it does not control the robot or replace
live localization. The [audit and reproduction guide](docs/TWIN_AUDIT.md) includes
40 full-twin and 40 paired ablation trials, and `scripts/reproduce_twin_audit.py`
verifies those frozen archived results within `1e-12`.

Building on that audit without modifying any of the eight archive-locked files,
the **[560-trial Digital Twin observability and mismatch study](docs/DIGITAL_TWIN_EXPERIMENT.md)**
evaluates four paired estimators (`VelocityEKF`, `NoTractionTwin`, `AMRDigitalTwin`,
and rotational-SNR-weighted `ExcitationGatedTwin`) across four trajectory curvature
regimes (`figure_eight`, `constant_circle`, `warehouse_stadium`, `straight_line`),
seven slip/sensor-fault mechanisms (`nominal`, `slip_matched`, `slip_half_linear`,
`slip_linear_only`, `slip_yaw_only`, `4 s` `sensor_imu_dropout`, and `+0.035 rad/s`
`sensor_gyro_bias_step`), and 20 independent seeds (`2001..2020`, `2,240` scored
trajectories with `10,000`-resample paired bootstrap 95% CIs):

![Multi-Trajectory Digital Twin Comparison](docs/experiments_twin_generalization/comparison.png)

- `ExcitationGatedTwin` reduces `AMRDigitalTwin`'s `slip_yaw_only` excess error by
  **65.1%–79.2%** across all turning trajectories, prevents straight-aisle `s_min`
  collapse under a sudden gyro bias step (`2.6135 -> 1.1778 m`), and maintains
  **`0.0504–0.1804 m` RMSE** across a `4 s` IMU dropout via wheel-yaw fallback,
  while confirming theoretical unobservability under pure longitudinal (`slip_linear_only`)
  and zero-turn (`straight_line`) slip.
- Reproduce via `scripts/run_twin_experiment.py`; all unit and `CTest` checks are
  documented in [docs/VERIFICATION.md](docs/VERIFICATION.md).


### Candidate and related-project evidence notes

These notes describe the candidate evidence and related repositories; each simulation result has the scope documented in its own project.

- **[ros2-amr-tracking-fusion-telemetry](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry)**: Lyapunov-style nonlinear tracking control, six-state wheel–IMU velocity/gyro-bias EKF with conservative consider-pose update, 560-trial digital twin slip-observability study, and WebSocket telemetry.
- **[ros2-amr-slam-navigation](https://github.com/youseefahmed794/ros2-amr-slam-navigation)**: 2D LiDAR mapping with SLAM Toolbox, AMCL localization, and Nav2 warehouse navigation validated in Gazebo Harmonic simulation.
- **[ros2-manipulation-grasping](https://github.com/youseefahmed794/ros2-manipulation-grasping)**: 6-DOF robotic manipulator with C++17 DLS inverse kinematics, quintic trajectories, 3D point-cloud perception, antipodal grasp planning, and Gazebo pick-and-place.
- **[sim2real-robot-rl](https://github.com/youseefahmed794/sim2real-robot-rl)**: MuJoCo 3.17 quadruped locomotion study comparing an onboard-gyro tracking trot baseline against PyTorch PPO under held-out friction, payload, push, and latency suites.

## Gazebo and remaining work

The separate [timestamp-paired Gazebo benchmark](docs/TIMED_GAZEBO_BENCHMARK.md) checks actual controller references and raw EKF odometry against time-matched ground truth. Its first fresh isolated capture and the subsequent three staged 30 s repetitions are reported above; neither revises or reproduces the historical December recordings.

Run the graphical simulation with `ros2 launch ros2_amr_nmpc_telemetry amr_gazebo.launch.py gui:=true rviz:=true`. The gray curve is the reference, teal is Gazebo ground truth and orange is the wheel/IMU estimate. The controller consumes only the estimate. The reference path is a complete curve with a shared publication stamp. Use the controller's elapsed time for timed tracking comparisons.

The Gazebo model places its 8 kg chassis mass 75 mm behind the drive axle and bounds linear acceleration and braking at 2.5 m/s² to limit pitch. The configured gyro has zero bias and 0.01 rad/s white noise. This launch fixes bias to zero and uses variance 0.0001 so contact-induced wheel yaw error cannot become a learned gyro offset. The numerical model keeps its original bias estimation. The 25 Hz wall timer reduces repeated clock samples under rendering load. A frozen clock still produces stop commands and the independent 0.2 s command watchdog remains active. Slow simulation or lost sensor data can still interrupt motion.

The [uncut December ROS 2 Jazzy / Gazebo Harmonic + RViz simulation](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry/releases/tag/demo-gazebo-tracking-2026-12) documents a recorded run. Earlier matched-run and demo RMSE figures remain in the original artifacts, but the tracking and estimation measurements are provisional pending timestamp-pairing revalidation. Do not use those numbers as a verified tracking-accuracy claim. No hardware validation is established.

The optional headless Gazebo launch is `ros2 launch ros2_amr_nmpc_telemetry amr_gazebo.launch.py gui:=false rviz:=false`. It uses simulated time, DiffDrive/IMU plugins, a ROS bridge, the C++ controller, and a command gate. A [historical run before the Gazebo model changes](docs/release/host-gazebo-20261020T192814Z/gazebo.json) reports 0.8024 m tracking RMSE over 20.027 simulated seconds, with controller-stall stopping and recovery. There is still no full Gazebo fault matrix, long-duration Gazebo validation, or hardware validation. The physical sensor axes, offsets, contacts, and failure behavior still require review.

LiDAR integration, SLAM Toolbox, and Nav2 are **planned, not implemented**. Other planned work includes external pose correction, wheel-slip handling, broader Gazebo fault testing, hardware sensor calibration and testing, and real-time validation. Velocity-only sensing cannot recover absolute pose after slip or outages. No obstacle avoidance, hardware safety certification, or hard real-time guarantee is claimed.

The Dockerfile describes the intended Jazzy environment; automated ROS 2 Jazzy builds and CTest checks run via GitHub Actions on pull requests (see `.github/workflows/ci.yml`). See the preparation record and [verification guide](docs/VERIFICATION.md) for what was executed locally.

## Robotics & Embodied AI Graduate Portfolio Series

This repository is part of the robotics and physical AI graduate portfolio by **[Youseef Abdel Tawwab](https://github.com/youseefahmed794)**:
1. **[ros2-amr-tracking-fusion-telemetry](https://github.com/youseefahmed794/ros2-amr-tracking-fusion-telemetry)**: Nonlinear tracking control, 6-state EKF sensor fusion, and live WebSocket telemetry digital twin.
2. **[ros2-amr-slam-navigation](https://github.com/youseefahmed794/ros2-amr-slam-navigation)**: 2D LiDAR graph SLAM, Nav2 autonomous navigation, AMCL probabilistic localization, and dynamic obstacle avoidance in Gazebo Harmonic.
3. **[ros2-manipulation-grasping](https://github.com/youseefahmed794/ros2-manipulation-grasping)**: 6-DOF robotic manipulator, C++17 DLS inverse kinematics, quintic polynomial trajectories, 3D point cloud perception, and antipodal grasp planning.
4. **[sim2real-robot-rl](https://github.com/youseefahmed794/sim2real-robot-rl)**: Classical quadruped gait simulation and exploratory PPO experiments in MuJoCo; learned forward walking and physical transfer remain unvalidated.

## License and credits

The existing MIT license and copyright notice are preserved in [LICENSE](LICENSE); see [third-party references and provenance](THIRD_PARTY_NOTICES.md). Maintained by [Youseef Abdel Tawwab](https://github.com/youseefahmed794).
