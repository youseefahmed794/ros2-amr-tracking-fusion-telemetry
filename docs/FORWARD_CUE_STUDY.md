# When a delayed speed measurement helps a mobile robot

A wheel encoder measures wheel rotation. It cannot by itself tell whether a driven wheel
is moving the chassis or slipping. This offline experiment asks what a second, noisy
measurement of body speed could add, and how the answer changes when it arrives late.

## Main result

For each of 20 seeds, the same simulated drive is replayed with four estimators.
The table gives the mean of the per-run RMSEs for cumulative signed forward travel,
in metres, at 200 ms fixed latency. The unbiased sensor has noise even at zero bias.
The outage covers the full disturbance. Smaller errors are better.

| Traction | Delivery | Bias (m/s) | Wheels | Arrival | Aligned | Calibrated |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Coupled slip | Full | 0 | 0.8564 | 0.1206 | 0.0275 | 0.0378 |
| Coupled slip | Random 20% loss | 0 | 0.8564 | 0.1329 | 0.1826 | 0.1773 |
| Coupled slip | Outage | 0 | 0.8564 | 0.6911 | 0.8568 | 0.8471 |
| Coupled slip | Random 20% loss | +0.04 | 0.8564 | 0.6442 | 0.7245 | 0.1773 |
| Linear loss only | Random 20% loss | 0 | 0.8539 | 0.1334 | 0.1821 | 0.1768 |
| Yaw loss only | Random 20% loss | 0 | 0.0136 | 0.1054 | 0.0131 | 0.0300 |
| Nominal | Random 20% loss | +0.04 | 0.0136 | 0.4699 | 0.5504 | 0.0300 |

With complete delivery and coupled slip, alignment beat arrival in all 20 seeds.
Aligned RMSE ranged from 0.0196 to 0.0358 m at 200 ms. The means at zero and
600 ms were 0.0118 and 0.0689 m. Fixed calibration removes a constant offset
but introduces estimation noise, which can hurt on clean runs.

### Why the ordering reverses

With random loss and coupled slip, arrival beat alignment in all 20 seeds at
200 ms and zero bias. For a cue captured at tick j and delivered at i, the extra
increment made by the arrival method relative to alignment is exactly

    dt * (wheel[j] - wheel[i])

The cue value cancels. This term depends on the wheel speeds and delivery pattern.
In the random-loss case the mean final signed error changed from +0.24162 m
(aligned) to +0.15914 m (arrival). With complete delivery it changed from
+0.00566 m to −0.09890 m. A timing error can offset a missed correction on this
path. It offers no general advantage. The test suite checks the identity directly.

## Reproduction

Use a clean checkout with Python 3.10+ and NumPy. The recorded run used Python
3.12.16 and NumPy 2.3.5 in a single-threaded cloud process. From the project root,
choose an output directory that does not exist.

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -m unittest discover -s test -p 'test_forward_cue.py' -v
python3 scripts/forward_cue_study.py forward-results
python3 scripts/verify_forward_cue.py forward-results/pairs.csv
```

The [runner](../scripts/forward_cue_study.py) writes one row for each matched
comparison in pairs.csv, 72 groups in means.csv and runtime and digest information
in manifest.json. Two fresh runs on the same stack produced identical files.
The [event-loop verifier](../scripts/verify_forward_cue.py) reuses the simulated
plant and regenerates the measurements. It checks each of 1,440 rows using a
separate scalar integration loop with tolerance 1e−10. The observed maximum absolute
difference was 1.49e−13. This checks the calculation. Plant fidelity remains untested.

## Study design

- Run the [existing simulator](../ros2_amr_nmpc_telemetry/twin_experiment.py) on the
  figure eight for 30 s. Reuse the EKF and controller. Simulate at 100 Hz and
  sample at 50 Hz, starting at zero through 29.98 s. The truth is the signed
  integral of the plant's forward velocity at 100 Hz. It includes reverse travel.
- Use seeds 41001–41020 in four traction regimes. From 12 s (inclusive) to 16 s
  (exclusive), multiply forward and yaw response by (1,1), (0.65,1), (1,0.65)
  or (0.65,0.65). Each seed is paired across regimes. This creates 80 traces
  and 18 replay conditions per trace. The 1,440 rows are dependent comparisons.
- Generate a hypothetical body-speed cue from sampled simulator velocity plus
  Gaussian noise (standard deviation 0.02 m/s). Two separate NumPy random streams
  seeded by the trial seed and 73017 generate sensor noise and loss. Keep the
  same draws across conditions. Cross constant biases 0 and +0.04 m/s with
  delays 0, 200 and 600 ms and full, independent 20% loss or a four-second outage.
  Speed is read after the previous plant step. Thus the missing captures during
  the outage are ticks 601–800, at 12.02 through 16.00 s.
- The [estimators](../ros2_amr_nmpc_telemetry/forward_cue.py) see wheel observations,
  observed cues and delay only. Tick zero is the origin. Each later tick contributes
  the measured wheel speed times 0.02 s. On delivery the arrival estimator adds
  0.02 times the difference between cue and current wheel speed. Alignment instead
  uses the wheel speed at capture. A lost or still-pending packet makes no correction.
  Previous outputs are never revised. Delay is fixed, so deliveries stay ordered.
- Calibration estimates one constant cue-minus-wheel offset using only captured
  ticks 1–250. After this assumed slip-free period it subtracts that value from
  each aligned residual. Fewer than 100 usable pairs disables correction. These
  are exploratory settings. A changing bias or slip during calibration can break
  the assumption. The estimators never use future cues or receive fault labels.

## Scope and next check

The simulated sensor shares a motion model with the truth and has independent
noise by construction. An actual camera or Doppler sensor would also have its
own clock, scale and failure modes. This sensitivity experiment provides no field
accuracy estimate. No ROS nodes, physical actuators or live estimators are changed.
Do not compare this signed-progress metric directly with earlier XY error tables.
A useful next check is a held-out speed profile with a drifting offset and
temporally clustered losses independent of the slip window.
