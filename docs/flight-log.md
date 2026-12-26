# Flight validation and failure analysis

Each linked run started a fresh Ubuntu checkout. Linux jobs used ROS 2 Jazzy, Gazebo Harmonic 8.16.0, PX4 v1.16.0, Micro XRCE-DDS Agent v2.4.3 and the [software camera profile](sitl.md). The target is a stationary 36h11 tag on level ground in the empty default world. All times below are simulation seconds unless qualified. See the [first paired campaign](#first-paired-campaign) below for SITL results and the [experiment report](experiments.md) for the offline comparison.

## From a blank image to a confirmed landing

* [Stationary investigation](calibration.md) includes the original frames, OpenCV replay and both calibration resolutions. The camera received images while the pad was absent. Sending the SDF inline and waiting for the model resolved the spawn race. The AprilTag quad finder then resolved a second failure specific to the rendered border.
* [51842364176](https://github.com/darunr1/AeroDock/actions/runs/51842364176) passed calibration. A missing Python dependency prevented MAVProxy from providing the ground station link. The launcher now checks MAVProxy and CI installs future 1.0.0. Heading validity gates visual control after takeoff because the estimator can finish heading initialization in flight.
* [51843125751](https://github.com/darunr1/AeroDock/actions/runs/51843125751) reached ALIGN. The controller stopped on its 350 ms wall watchdog. The [onboard record](../results/phase2/sitl/attempts/51843125751/nominal_01) has 57 saved frames over about 13.9 simulated seconds. Software rendering now uses a separate 640 × 480 model overlay, a 20 Hz requested image rate and 0.6 target real-time factor. The watchdog and 200 ms observation limit are unchanged.
* [51843723339](https://github.com/darunr1/AeroDock/actions/runs/51843723339) passed 30/30 at the new resolution. The [nominal recording](demo.md) reached Offboard at 1.352, arm at 1.872, airborne at 3.640, ACQUIRE at 13.624, ALIGN at 13.676 and DESCEND at 18.356. It requested landing at 27.716, entered AUTO_LAND at 27.768, confirmed landed at 29.952 and disarmed at 31.980. The independent recorder measured 0.01537 m horizontal error at confirmation.
* The next recovery attempt [in the same archive](../results/phase2/sitl/attempts/51843723339.zip) rejected a non-advancing status timestamp just after AUTO_LAND. No touchdown is credited. It did not log whether that timestamp was equal or older. Later jobs logged equal PX4 status stamps. A repeat can update failsafe state without renewing the receipt deadline. A backward stamp still invalidates the stream. The regression also rejects a stale land detector after AUTO_LAND.

## First paired campaign

[Run 51844728820](https://github.com/darunr1/AeroDock/actions/runs/51844728820) at 489ee46 missed the nominal target. The [archive](../results/phase2/sitl/attempts/51844728820.zip) contains all 30 attempt directories, metrics, plots and the logs used for scoring. Both gains passed 5/5 fault checks. Primary nominal success was **6/10**, with 9 confirmed touchdowns including abort landings. Their median, RMSE and maximum error were 0.02543 m, 1.31109 m and 3.92674 m. Reduced gain achieved 9/10 with 9 confirmed and 0.01637 m, 0.02266 m and 0.04485 m respectively.

| Case | Observation |
|---|---|
| Primary nominal_05 and baseline nominal_00 | Wall stalls during takeoff. Neither had a confirmed touchdown. |
| Primary nominal_06 | Large drift, intermittent observations and a recovery timeout. Fallback landed 0.205 m away. |
| Primary nominal_07 | ACQUIRE took 57.62 s from prestream. The final confirmation sequence exceeded the mission deadline. PX4 also reported a battery warning. |
| Primary nominal_08 | ACQUIRE at 72.02 s, zero valid guidance ticks and abort after 5 s. The fallback landed 3.927 m away. This is included in the error distribution. |

All four primary misses ran on the same host. During the two seconds before the first armed sample, [MAVLink velocity and attitude measurements](../results/phase2/sitl/attempts/preflight_51844728820.csv) on those trials showed peak speeds of 1.30–2.09 m/s and peak tilt of 9.1–15.1°. Gazebo logged less than 0.001 m of horizontal displacement before arm. The six other starts stayed below 0.145 m/s and 1°. This establishes an inconsistent pre-arm estimate. The logs do not isolate the underlying sensor or scheduling cause, and the association cannot establish a gain effect.

To repeat the forensic calculation on the original evaluation artifact, install `pymavlink==2.4.50` in a separate analysis environment with the offline requirements. Run `python scripts/preflight.py paired/feedback preflight.csv` after extracting the artifact. The compact repository ZIP excludes the binary MAVLink stream. The script computes the norms of LOCAL_POSITION_NED velocity and the tilt from ATTITUDE at their independent timestamps. The MAVProxy 1.8.71 log writer sometimes reports a thread exception during teardown. The analysis uses the pre-arm portion with reported sample counts. Flight scoring uses ROS telemetry and independent Gazebo poses.

The new flat-ground readiness check requires two uninterrupted seconds with speed ≤0.15 m/s and tilt ≤3°, alongside valid estimator data, PX4 preflight approval and landed state. It has no access to truth. These additional launch limits were chosen after observing the first campaign. A preflight timeout still counts as a failed slot.

## Separate negative tests

[Run 51845597550](https://github.com/darunr1/AeroDock/actions/runs/51845597550) at cb6e723 passed the calibration rerun and all diagnostics. [Archive](../results/phase2/sitl/attempts/51845597550.zip) includes assessment, outcome, tick, PX4 console and truth logs. None of these trials replaces a scored case.

| Fault | Evidence | Outcome |
|---|---|---|
| 1.5 s loss in descent | 29/29 suppressed ticks with zero requested descent | Reacquired, repeated dwell, landed 0.01432 m away |
| Timestamp aged by 1 s | All 5 corrupted observations rejected | Recovered, 0.00842 m |
| Wrong ID 1 | All 5 rejected | Recovered, 0.00382 m |
| Nonfinite depth | All 5 rejected | Recovered, 0.01950 m |
| DDS agent terminated during ALIGN | Last tick before cut 13.340 s, ABORT and heartbeat stopped at 13.548 s | PX4 console logged failsafe, landing detection and disarm |

These perception faults modify observations before supervision. They cannot measure the behavior of the detector under real occlusion. The DDS cut is a process-level interruption. Its 0.208 s interval is relative to the last logged tick before termination. The detached ROS node cannot confirm landing or supply a scored error for that test.
