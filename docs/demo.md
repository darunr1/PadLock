# Demonstration and interview guide

**Recording pending.** The checked-in figure was generated from offline telemetry. There is no verified SITL video link yet.

## Record real evidence

For an onboard recording, install FFmpeg on Ubuntu with `sudo apt install ffmpeg`. In a sourced simulation shell, run `python3 scripts/sitl.py nominal_01 --record` and `python3 scripts/sitl.py descent_long --record` separately after calibration. Use `python3 scripts/encode.py results/sitl/<UTC>/nominal_01` or the corresponding descent_long directory. The optional recorder saves received camera views with tick status below the image, a frames.csv time index and a variable-frame-rate MP4 when encoded. Observe the onboard scene even when the injector hides observations from the supervisor. Recording carries extra CPU cost and is disabled for benchmarks. Check assessment.json and the last frame before presenting a clip. Use the desktop method below for another perspective.

1. Use an isolated Linux desktop with functioning Gazebo rendering. Complete [M1 and M2](sitl.md) first. In the same sourced terminal, run `python3 scripts/sitl.py nominal_01` without the headless flag. Start recording **before** launch so the entire sequence is available. Use the desktop screen recorder or OBS with desktop capture at 1080p/30 fps. Keep the Gazebo view, UTC run directory and terminal visible. Use a second terminal in the repository for `tail -F results/sitl/<UTC>/nominal_01/mission.log`. Substitute the printed directory.
2. Repeat with `python3 scripts/sitl.py descent_long`. Capture the 1.5 s interruption, transition to RECOVER, renewed alignment and final outcome. Record a failure as a failure. Never replace missing footage with a rendered trajectory.
3. Keep each uncut recording beside its raw attempt. Check the matching ticks.csv for Offboard, request, AUTO_LAND, confirmed and disarmed transitions. Compare the terminal trajectory with truth.csv. Confirm no positive guided down command on invalid ticks. For the quantitative summary, use the complete scored suite and disclose if the recording is a separate run.
4. Only after reviewing the clips, attach them to a GitHub release or PR and link them from the README with commit, scenario and UTC identifiers. Keep large videos out of Git. Remove personal notifications and unrelated windows before sharing.

## Five-minute walkthrough

| Time | Demonstrate |
|---|---|
| 0:00–0:40 | State the simulation-only scope and point to the evidence status. Define horizontal error and why a landing command cannot prove contact. |
| 0:40–1:30 | Trace the architecture diagram. Explain why the evaluator can see Gazebo world position and the supervisor cannot. Sketch how the downward optical axes rotate into NED. |
| 1:30–2:30 | Run the offline command and open the nominal trajectory. Explain the 0.60 m/s cap, 8 cm alignment radius, 0.5 s dwell and 0.55 m handoff. Show a verified nominal recording only when one exists. |
| 2:30–3:30 | Open descent_long and descent_timeout tick logs. Compare the down request before and after loss. Show recovery footage only when verified. Point out that the timeout counts as a fault pass and an unsuccessful landing. |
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

* Implemented and tested an OpenCV AprilTag landing supervisor with bounded NED velocity commands, timestamp checks, recovery and terminal handoff in a Python simulator.
* Compared two controller gains across 30 deterministic simulation runs. The primary setting met 10/10 nominal checks and 5/5 interruption checks, including one expected abort.

Omit live PX4 accuracy, flight hours, aircraft deployment and hardware claims until independently measured.
