# AMR Twin Audit and Runtime Verification Guide

## 1. Offline Twin & Slip-Detector Checks

From the repository root with `PYTHONPATH=$PWD` and `OPENBLAS_NUM_THREADS=1`:

```bash
OPENBLAS_NUM_THREADS=1 PYTHONPATH=$PWD python3 -m pytest -c /dev/null --noconftest -o addopts= -p no:cacheprovider -v test/test_digital_twin.py test/test_slip_detector.py test/test_twin_replay.py

OPENBLAS_NUM_THREADS=1 PYTHONPATH=$PWD python3 scripts/reproduce_twin_audit.py --output-dir /tmp/amr-twin-audit-quick --seeds 1201 1202 --verify-archive
```

Omit `--seeds` to run all ten archived seeds (`1201`–`1210`); per-seed metrics are verified against the frozen archive at absolute tolerance `1e-12` (see [docs/TWIN_AUDIT.md](TWIN_AUDIT.md)).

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

`colcon test` covers C++/Python parity, runtime-node callbacks, and `command_watchdog_node` DDS readiness (`test/test_runtime_nodes.py`).

## 3. Recorded Verification

- **Recorded 2026-12-09:** offline pytest 38 passed in 0.51 s; archive reproduction verified for seeds 1201-1202 (`16` trials, `ARCHIVE_VERIFIED: True`). The full colcon test was not rerun locally in this step; GitHub CI `'ROS2 build and regression tests'` passed on `e5d23b6`.

## 4. What These Checks Do Not Establish

- Live twin integration into the estimator or controller.
- Closed-loop traction correction gains.
- Independent held-out trajectory generalization.
- Physical hardware validation.
