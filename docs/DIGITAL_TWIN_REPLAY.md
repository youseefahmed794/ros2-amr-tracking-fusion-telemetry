# Offline AMR digital twin replay

The replay feeds simulated wheel/IMU samples into a separate dead-reckoning model and aligns its output with simulator truth and the baseline EKF at sensor time. It does not replace the EKF, command the robot, or run as a ROS node.

## Reproduce

Use an environment with Python, NumPy and pytest. Run from the repository root:

```bash
python3 -m pytest -q test/test_slip_detector.py test/test_digital_twin.py test/test_twin_replay.py
python3 scripts/digital_twin_replay.py
```

The replay script creates or overwrites `docs/twin_demo/replay.json`. It exports 300 time-aligned samples per scenario at 10 Hz, with ground truth, estimated and reference poses, slip flags, traction and gyro-bias estimates.

## Verified local run

Exploratory comparison, seed 1101, 30 seconds per scenario. The slip run injects traction 0.65 from 12 to 16 seconds. The values below are mean Euclidean XY position errors in meters, not tracking RMSE.

| Scenario | Baseline EKF | Offline twin |
| --- | ---: | ---: |
| Nominal | 0.085 | 0.051 |
| Injected slip | 0.764 | 0.365 |

In the nominal run the twin ended with higher position error (0.145 m vs 0.104 m). The two JSON runs matched byte-for-byte in the verified environment. The 38 focused tests passed there, including timestamp alignment and restoration of the original sensor method.

This is one exploratory simulation seed, not evidence of general superiority. The model assumes traction affects linear and angular motion equally; real slip may not. No online Gazebo integration, control intervention, physical validation, or hardware testing was performed. The generated JSON is not included in the commit.
