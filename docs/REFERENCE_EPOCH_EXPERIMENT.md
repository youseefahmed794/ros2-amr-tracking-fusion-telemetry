# One-shot reference epoch experiment (new scheduling, new staged simulation)

The earlier staged readiness run proved recorder readiness but the first active reference had source stamp and elapsed time both 4.937 s, reference XY (2.831702, 0.935111 m) while truth was near origin. The unchanged controller constructor set its reference origin from the initial ROS clock. The inferred near-zero epoch is consistent with the emitted phase; the constructor timestamp was not independently logged. This experiment evaluates a focused scheduling change, not a proven correction to all tracking or clock problems.

## Candidate scheduling

Both C++ and Python controllers initialize the same one-shot integer-nanosecond reference epoch at the **first active tick after their existing freshness and dt guards pass**. Elapsed is exactly zero at this tick. Future active ticks compute ROS elapsed since that fixed origin; stops do not change it, and the existing stop/reset, command bounds, dt/freshness/future-state rejection, tracker law/gains, estimator, QoS, watchdog and launch configuration remain. The C++ and Python preexisting dt upper bounds remain 100 ms and 200 ms respectively. A narrowly added fail-closed reference-domain guard stops if the clock is below the fixed epoch, rather than emitting negative phase or rebasing. Clock pauses and oversized jumps still trigger the existing guards; when valid time/state return, phase is elapsed since the original epoch, not a restart. This scheduling changes the reference and therefore commands, without changing the tracking law or relaxing safety checks.

## Predeclared experiment

One bounded isolated headless civilian Gazebo capture with the exact PR #12 staged plant/readiness protocol and PR #13 import-path correction. No change to pre-arm support/graph/initial origin gates, launch sequence, first active reference as start of fixed 10 simulated-second scoring window, existing truth/clock/pair coverage and gap limits, or cleanup. No physical robot. No retries or result selection. Capture, readiness proof replay, original time-paired replay, and a separate observed phase check must all complete; failed runs remain explicit. The phase check requires the first observed active reference to start at elapsed 0 and reference XY origin, then all observed active stamps/elapsed to agree to 2 microseconds (six-decimal telemetry precision) with one epoch. Missing first tick or rebase is not repaired from data.

The exact previous PR #12 staged capture is historical evidence for this new scheduling hypothesis, not a paired or seeded A/B experiment. The import-correction CI attempt is also a separate uncontrolled repetition, not a selected baseline. Compare observed metrics descriptively only (including failures and phase offsets), not causally or with generalized accuracy. The simulator seed, startup scheduling, and clock jitter were not explicitly controlled in prior trials. Do not perform duplicate baseline runs merely to find a favorable outcome.

## Verification without a robot

- Pure exact integer phase parity fixtures compile C++ and compare Python across delayed startup, skipped invalid ticks, negative elapsed and rollback, duplicate stamps, stops/recovery and large absolute ROS timestamps.
- Existing 3,000-step stateful C++/Python tracker parity retains the same control law.
- Real C++ callback synthetic clock probe and Python callback fixture verify first eligible phase 0, no epoch initialization before valid state/dt, zero/oversized dt and future-state stops, backward-clock stop, and recovery without rebasing; no physical plant is launched in these fixture domains.
- Staged simulation and independent replay check observed reference phase and evidence-quality gates, not hardware validation or elimination of executor/clock jitter. If reference timing succeeds but a strict gate fails, report no RMSE and retain the failure.
