# Demonstration and interview guide

After [cloning AeroDock](../README.md#reproduce-the-experiment), play the two H.264 captures in `results/phase2/sitl/` or download them via the links below. Each shows the Gazebo downward camera, the controller's result for the observation, and a north-up track from the independent Gazebo recorder. The ring marks the 25 cm acceptance radius. The log card at the end reports the final state even if the last camera frame arrived before disarm.

| Video | What to watch | Source |
|---|---|---|
| [Nominal landing](../results/phase2/sitl/nominal_01.mp4?raw=true) | Tag acquisition at 13.68 s, first descent at 18.36 s, AUTO_LAND at 27.77 s, landed at 29.95 s, disarmed at 31.98 s. Horizontal error 1.54 cm. | [Run 51843723339](https://github.com/darunr1/AeroDock/actions/runs/51843723339), 7f1cba3, 20:32:40 UTC, [logs](../results/phase2/sitl/attempts/51843723339.zip) |
| [Recovery from a 1.5 s dropout](../results/phase2/sitl/descent_long.mp4?raw=true) | At 18.04 s, the visible tag is masked from guidance. Watch the down request go to zero, then renewed alignment. AUTO_LAND at 27.98 s, landed at 30.16 s, disarmed at 32.14 s. Horizontal error 1.43 cm. | [Run 51845597550](https://github.com/darunr1/AeroDock/actions/runs/51845597550), cb6e723, 20:49:35 UTC, [logs](../results/phase2/sitl/attempts/51845597550.zip) |

![Actual onboard frame with masked observation and recorded ground track](../results/phase2/sitl/recovery.png)

These are separate validation flights on 2026-12-25, outside the scored suites. The first run subsequently failed its recovery step. Its nominal clip contains momentary detection losses before the small-tag retry was introduced. Both videos predate the extra level-and-stationary ground check. They show a sampled onboard feed at simulation timestamps, with state overlays generated after flight. The aircraft-shaped silhouette on the ground is a shadow. The supervisor receives no Gazebo position.

## Record real evidence

For an onboard recording, install FFmpeg on Ubuntu with `sudo apt install ffmpeg`. From `~/AeroDock` in a sourced simulation shell, run `python3 scripts/sitl.py nominal_01 --record` and `python3 scripts/sitl.py descent_long --record` separately after calibration. Use `python3 scripts/encode.py results/sitl/<UTC>/nominal_01` or the corresponding descent_long directory. The optional recorder saves received camera views with tick status below the image, a frames.csv time index and a variable-frame-rate MP4 when encoded. Observe the onboard scene even when the injector hides observations from the supervisor. Recording carries extra CPU cost and is disabled for benchmarks. Check assessment.json and the last frame before presenting a clip. Use the desktop method below for another perspective.

To recreate the telemetry overlay from a trial that contains frames, run `python3 scripts/demo.py results/sitl/<UTC>/nominal_01 results/review.mp4` with a fresh output filename. GitHub Actions stores the original JPEG sequences in its time-limited artifacts. The checked-in ZIPs preserve the frame indices and logs. The MP4s are already encoded.

1. For an external view, use an isolated Linux desktop with functioning Gazebo rendering. Complete [M1 and M2](validation.md) using the [SITL runbook](sitl.md) first. In the same sourced terminal, run `python3 scripts/sitl.py nominal_01` without the headless flag. Start recording **before** launch so the entire sequence is available. Use the desktop screen recorder or OBS with desktop capture at 1080p/30 fps. Keep the Gazebo view, UTC run directory and terminal visible. Use a second terminal in the repository for `tail -F results/sitl/<UTC>/nominal_01/mission.log`. Substitute the printed directory.
2. Repeat with `python3 scripts/sitl.py descent_long`. Capture the 1.5 s interruption, transition to RECOVER, renewed alignment and final outcome. Record a failure as a failure. Never replace missing footage with a rendered trajectory.
3. Keep each uncut recording beside its raw attempt. Check the matching ticks.csv for Offboard, request, AUTO_LAND, confirmed and disarmed transitions. Compare the terminal trajectory with truth.csv. Confirm no positive guided down command on invalid ticks. For the quantitative summary, use the complete scored suite and disclose if the recording is a separate run.
4. Only after reviewing the clips, attach them to a GitHub release or PR and link them from the README with commit, scenario and UTC identifiers. Keep large videos out of Git. Remove personal notifications and unrelated windows before sharing.

## Five-minute walkthrough

| Time | Demonstrate |
|---|---|
| 0:00–0:40 | State the simulation-only scope and point to the evidence status. Define horizontal error and why a landing command cannot prove contact. |
| 0:40–1:30 | Trace the architecture diagram. Explain why the evaluator can see Gazebo world position and the supervisor cannot. Sketch how the downward optical axes rotate into NED. |
| 1:30–2:30 | Play the nominal clip. Explain the 0.60 m/s cap, 8 cm alignment radius, 0.5 s dwell and 0.55 m handoff. Pause on the log card to distinguish the handoff from landing and disarm. |
| 2:30–3:30 | Play the recovery clip. Pause at 18.7 s and compare the down request before and after loss. Contrast the timeout log, where a successful fallback still counts as an aborted mission. |
| 3:30–4:20 | Compare the two gains and their denominators. Show where ideal velocity tracking makes the residuals unrealistically small. Distinguish host compute milliseconds from simulated mission seconds. |
| 4:20–5:00 | Show a failed integration gate and its diagnostic. Describe the next test, including what would falsify the expected behavior. State clearly which experiments you personally reproduced. |

## Interview questions to rehearse

* **Why proportional control?** Explain how saturation bounds the horizontal speed vector even on diagonal approaches. Discuss noise, delay and what a higher gain could do on a real velocity loop.
* **Why use camera calibration?** Relate K, the known black square size and corner order to pose recovery. Explain how a sign error or unmodeled tilt can look like a lateral offset. Use the centered-tag solver regression as a concrete debugging example.
* **How is freshness measured?** Identify the timestamp domains, the stale threshold, receipt watchdogs and why an advancing clock matters. A cached valid frame cannot sustain alignment dwell by itself.
* **What does fail-safe mean here?** The supervisor stops guided descent. The adapter requests terminal mode or stops the heartbeat on communication loss. PX4 owns braking and contact detection. Verify that behavior independently.
* **How strong is the comparison?** It isolates gain on a small deterministic set. It cannot predict performance under wind, low texture, vibration, occlusion or scheduling jitter.

## Evidence-backed résumé wording

Use only after personally reproducing and understanding the work.

* Integrated a ROS 2 Jazzy AprilTag supervisor with PX4 SITL and Gazebo Harmonic, verifying autonomous takeoff, alignment, descent, AUTO_LAND, touchdown and disarm from recorded telemetry.
* Tested missing, stale, invalid and wrong-ID observations in simulation and verified PX4's fallback landing after interrupting the DDS agent.

Only quote accuracy alongside the campaign ID, success count, touchdown count and simulation conditions. Omit flight hours, aircraft deployment and hardware claims.
