# AMR Twin Audit and Runtime Verification Guide

## 1. Offline Twin, Slip-Detector & Multi-Trajectory Generalization Checks

From the repository root with `PYTHONPATH=$PWD` and `OPENBLAS_NUM_THREADS=1`. Use an explicit, fresh output directory for each twin study. Existing evidence and report files are not overwritten; older archived regeneration commands referring to tracked paths must be redirected to a new directory. A subset of seeds is a smoke check, not the archived full study. The fault window must fit within the requested duration, and seeds must be unique.

```bash
OPENBLAS_NUM_THREADS=1 MPLCONFIGDIR=/tmp/amr-mpl PYTHONPATH=$PWD \
  python3 -m pytest -c /dev/null --noconftest -o addopts= -p no:cacheprovider -v \
  test/test_digital_twin.py test/test_slip_detector.py test/test_twin_replay.py test/test_twin_experiment.py

OPENBLAS_NUM_THREADS=1 PYTHONPATH=$PWD \
  python3 scripts/reproduce_twin_audit.py --output-dir /tmp/amr-twin-audit-quick --seeds 1201 1202 --verify-archive

RUN_ROOT="$(mktemp -d)"
OPENBLAS_NUM_THREADS=1 MPLCONFIGDIR=/tmp/amr-mpl PYTHONPATH=$PWD \
  python3 scripts/run_twin_experiment.py \
  --output-dir "$RUN_ROOT/study" --seeds 2001 2002
```

- Omit `--seeds` on `reproduce_twin_audit.py` to run all ten archived seeds (`1201`–`1210`); per-seed metrics are verified against the frozen `2026-11-22` archive at absolute tolerance `1e-12` (see [docs/TWIN_AUDIT.md](TWIN_AUDIT.md)).
- Omit `--seeds` on `run_twin_experiment.py` to regenerate the full `560`-trial (`2,240`-evaluation) multi-trajectory & multi-fault study across `figure_eight`, `constant_circle`, `warehouse_stadium`, and `straight_line` (see [docs/DIGITAL_TWIN_EXPERIMENT.md](DIGITAL_TWIN_EXPERIMENT.md)).

## 2. Full ROS 2 Build and Integration Test Suite

Run in an unused ROS domain without a physical robot attached:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=193 ROS_LOG_DIR=/tmp/amr-ros-logs OPENBLAS_NUM_THREADS=1
export MPLCONFIGDIR=/tmp/amr-mpl
colcon build --base-paths . --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
colcon test --packages-select ros2_amr_nmpc_telemetry --return-code-on-test-failure
colcon test-result --verbose
```

`colcon test` executes all registered `CTest` targets (`python_core`, `gyro_bias`, `simulation_faults`, `simulation_assets`, `slip_detector`, `digital_twin`, `twin_replay`, `twin_experiment`, `runtime_nodes`, `cpp_python_parity`, and `cpp_ros_smoke`).

## 3. Recorded Verification

- **Recorded 2026-12-13:**
  - Offline Python test suites (`7` modules): **74 passed, 0 failed, 0 skipped** (`49` passed across the 4 digital-twin/slip modules including `1e-12` frozen-archive equivalence).
  - Frozen archive check (`reproduce_twin_audit.py --seeds 1201 1202 --verify-archive`): `ARCHIVE_VERIFIED: True` (`16` trials, all `8` archive-locked source SHA-256 hashes unchanged).
  - Full `560`-trial Digital Twin study (`run_twin_experiment.py`, seeds `2001..2020`): all four pre-declared hypotheses (`H1–H4`) confirmed with `10,000`-resample paired bootstrap 95% CIs ([docs/DIGITAL_TWIN_EXPERIMENT.md](DIGITAL_TWIN_EXPERIMENT.md)).
  - ROS 2 Jazzy `colcon build` + `colcon test` (`11` CTest suites): **`colcon test-result` 92 tests, 0 errors, 0 failures, 0 skipped**.

## 4. What These Checks Do Not Establish

- Closed-loop feedback of digital-twin traction estimates into the active `Tracker` or `VelocityEKF`.
- Observability of pure longitudinal slip (`slip_linear_only`) or zero-yaw straight-line slip without external exteroceptive or motor-current sensing.
- Physical robot hardware validation.
