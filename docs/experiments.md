# Experiment report

## Offline image-in-the-loop comparison

The [M0 run](../results/phase2/m0/README.md) established the unmodified 26-test baseline. The [paired experiment](../results/phase2/offline/manifest.json) used Windows 11, Python 3.12.16, NumPy 1.26.4, OpenCV 4.10.0 and Matplotlib 3.10.3. Both settings used the same deterministic starts, mission thresholds, synthetic camera and phase-relative faults. There is no random input. The seed field is null. Reproduce with `python -m padlock.benchmark` after the [offline setup](../README.md).

[Scenario outcomes](../results/phase2/offline/trials.csv) · [Full-precision metrics](../results/phase2/offline/metrics.csv) · [30 raw CSVs](../results/phase2/offline/ticks.zip)

![Offline horizontal error, nominal trajectories, states and case counts](../results/phase2/offline/performance.png)

| Gain (s⁻¹) | Cases | Checks passed | Successful landings | Valid guidance ticks | Median duration (s) | Compute p50 / p95 (ms) |
|---|---|---:|---:|---:|---:|---:|
| 1.2 | Nominal | 10/10 | 10/10 | 2,112/2,112 | 17.30 | 1.20 / 2.48 |
| 1.2 | Interruptions | 5/5 | 4/5 | 925/1,028 | 17.90 | 1.08 / 2.03 |
| 0.6 | Nominal | 10/10 | 10/10 | 2,439/2,439 | 19.10 | 1.19 / 1.95 |
| 0.6 | Interruptions | 5/5 | 4/5 | 1,099/1,202 | 19.55 | 1.13 / 2.01 |

| Gain (s⁻¹) | Confirmed simulated touchdowns | Median (m) | RMSE (m) | Maximum (m) |
|---|---|---:|---:|---:|
| 1.2 | Nominal, n=10 | 0.0000522 | 0.0000557 | 0.0000723 |
| 1.2 | Interruptions, n=4 | 0.0000211 | 0.0000323 | 0.0000521 |
| 0.6 | Nominal, n=10 | 0.000585 | 0.000601 | 0.000755 |
| 0.6 | Interruptions, n=4 | 0.000492 | 0.000562 | 0.000787 |

The synthetic plant integrates velocity exactly every 50 ms. With a level camera, quantized pixels and no disturbance, repeated corrections can converge to a numerical residual much smaller than one pixel. **These residuals do not establish real landing precision.** The original CLI computes a rounded median from per-case rounded values. The table uses unrounded touchdown rows.

The faster gain reduced median nominal duration by 1.80 s. Both settings met the same offline pass conditions. Feedback had 0 positive down commands across 103 invalid guided ticks. The slower setting also had 0/103. Its higher fault-case availability reflects more valid ticks over longer missions. The table counts valid guidance ticks, including fresh repeated samples when applicable. Durations include aborted attempts through termination. Offline compute time covers each tick's optional rendering and detection plus supervision, excluding CSV writes and dynamics. It is machine-specific.

## Failure analysis

* In both timeout trials, the 3 s interruption exceeded the 2 s recovery budget. The faster controller entered recovery at 6.80 s and aborted at 8.80 s. The baseline aborted at 10.40 s. Both had zero requested descent during loss. Neither trial supplies a touchdown error. The remaining four interruptions per setting reacquired, repeated alignment and finished.
* During development, the square-specific pose solver failed the perfectly centered stationary test. The iterative planar solution passed all three synthetic offsets. Pinhole geometry, a nominal mount and synthetic corners leave rendering, occlusion, tilt and actual calibration open.
* A paused simulator, stale telemetry or loss of Offboard must end the attempt. The pure lifecycle tests cover the software transition. Only a running PX4 instance can demonstrate the resulting mode and physical response in simulation.

## SITL

Neither offline run supplies SITL acceptance evidence. See the [gate status](../README.md), [test protocol](validation.md) and [Linux runbook](sitl.md). No live touchdown statistic can be inferred from this report.
