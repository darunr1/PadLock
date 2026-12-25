# Validation protocol

Run the gates in order. Retain each directory, including failed and interrupted launches. The [setup and commands](sitl.md) use a fresh world and PX4 working directory per attempt.

| Gate | Acceptance evidence |
|---|---|
| M0 · FR-01 | [Original pytest and all 15 outcomes](../results/phase2/m0/README.md), then the full regression |
| M1 · FR-02/03 | ROS interface tests, startup logs, advancing status, position, image and calibration streams, three stationary pose checks |
| M2 · FR-04/06 | Confirm Offboard, arm, takeoff, acquisition, alignment, descent, handoff, actual AUTO_LAND, a new landed sample after being airborne, and disarm |
| M3 · FR-05/07/08 | All 15 cases, startup failures retained, plus diagnostic faults, joined truth, metrics and plots |
| M4 | Reproduce from clean checkout, archive the logs, inspect real video and document outstanding limitations |

### Stationary calibration

The fixture extracts the pinned mono camera sensor, aims it down with image top east and positions three static cameras relative to a pad at ENU (8, 8) m, clear of the vehicle. Expected tag translation (north, east, down) in metres is (0, 0, 2), (0.35, −0.50, 3) and (−0.40, 0.25, 2.5). The black surface is 2.5 mm above the ground. The isolated sensor has no body lever arm. Save the first grayscale frame at each pose, K, source time, estimates and residuals. The engineering check requires ten advancing frames per pose, all within 5 cm horizontally and 15 cm in depth. These fixture tolerances are local diagnostics. The PRD touchdown criteria are separate. Verify orientation and visibility on the mounted X500 during M2.

### Scenario definitions

The [single scenario list](../ros2_ws/src/padlock/padlock/offline.py) specifies initial **vehicle relative to pad** (N, E) in metres. PX4 starts at world horizontal origin, so the pad is spawned at (−E, −N) in ENU. Actual starts can differ and are logged by the truth recorder.

| ID | Start (N, E) | Interruption |
|---|---|---|
| nominal_00–04 | (0, 0), (0.6, 0.4), (−0.6, 0.4), (0.6, −0.4), (−0.6, −0.4) | None |
| nominal_05–09 | (0.9, 0), (0, −0.8), (−0.9, 0.2), (0.4, 0.9), (−0.3, −0.9) | None |
| align_short | (0.7, 0.3) | ALIGN, 0.35 s |
| align_long | (−0.8, 0.5) | ALIGN, 1.00 s |
| descent_short | (0.5, −0.5) | DESCEND, 0.25 s |
| descent_long | (−0.5, −0.7) | DESCEND, 1.50 s |
| descent_timeout | (0.3, 0.4) | DESCEND, 3.00 s |

Mask observations at the first tick at least 0.25 s into the specified phase. Stop at the end of the half-open interval or earlier on termination. The suite tests loss at the perception-to-controller interface. It does not simulate network packet loss. Extra stale, invalid and wrong-ID injections are separate single-case diagnostics. Confirm the corrupt input in the log before interpreting any recovery.

### Scoring and evidence

* Require at least 9/10 nominal successes. Success requires COMPLETE and confirmed touchdown at ≤0.25 m. Evaluate median ≤0.15 m over **all measurable confirmed nominal touchdowns**, retaining misses outside the threshold. Report the number with matched truth. An unmeasurable landing cannot succeed. RMSE is the square root of the mean squared horizontal distance.
* Require 5/5 interruption checks. Each requires actual injection, RECOVER and zero down commands throughout injection. Four must reacquire and succeed. The long timeout must abort after the recovery budget. For SITL it must also confirm the fallback landing and disarm. An abort never counts toward successful landings.
* Require zero positive down commands on invalid guided ticks across both groups. The denominator spans ticks starting in ACQUIRE, ALIGN, DESCEND or RECOVER. Detection availability is valid ticks divided by guided ticks. Terminal PX4 landing is evaluated separately.
* SITL error uses the nearest Gazebo model pose within 100 ms of the first detector confirmation tick. This approximates position at detection. It cannot measure exact first physical contact. Durations use simulator seconds including prestream through final state. Wall timing uses consecutive controller updates. Empty metrics indicate no samples. A missing or malformed attempt fails its planned slot. Inspect `failure.txt`, `outcome.json`, logs and `trials.csv`. Never combine different runs to replace failures.
* Run `python3 scripts/sitl.py nominal_08 --fault telemetry` to terminate the agent process for that trial during ALIGN. The runner leaves PX4, Gazebo, and the ground station running. Check telemetry.json for an ABORT after readiness loss, heartbeat cessation and independent PX4 console evidence of auto-disarm by landing. This is a safety diagnostic outside the 15-case denominator. The disconnected ROS controller cannot confirm touchdown. Test a missing bridge before arm by running the read-only smoke test without terminal 3.

The [flight log](flight-log.md) tracks failed gates and diagnostic trials. The scored suites include a separate events.csv table of first observed milestones. Review times and detector stamps against the underlying ticks. Before presenting claims, reproduce the experiment personally and inspect the underlying logs. Disturbance sweeps are outside the reported benchmark.
