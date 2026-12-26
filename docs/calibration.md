# Stationary camera investigation

## Verified on Gazebo Harmonic

| Camera | Advancing poses within limits | Max horizontal residual | Max absolute depth residual |
|---|---:|---:|---:|
| [1280 × 960](../results/phase2/calibration/51842364176/calibration.csv) | 30/30 | 4.21 mm | 23.74 mm |
| [640 × 480 software profile](../results/phase2/calibration/51843723339/calibration.csv) | 30/30 | 6.26 mm | 40.88 mm |

The second profile uses a 269.97 px focal length, principal point (320,240) and unchanged optics. The three fixtures run at 5 Hz. The mounted camera is configured for 20 Hz. The same pose limits apply to both profiles.

The [calibration step in run 51842364176](https://github.com/darunr1/AeroDock/actions/runs/51842364176) passed all 30 samples. The subsequent flight step timed out before arming, so the workflow as a whole failed. [Measurements](../results/phase2/calibration/51842364176/calibration.csv) and [fixture](../results/phase2/calibration/51842364176/fixture.sdf) are preserved separately from the flight logs.

| Expected N, E, D (m) | Mean estimate N, E, D (m) | Max horizontal error (m) | Max depth error (m) | Passed |
|---|---|---:|---:|---:|
| 0, 0, 2 | 0, 0, 2.0091 | <0.00001 | 0.00907 | 10/10 |
| 0.35, −0.50, 3 | 0.3476, −0.4966, 2.9790 | 0.00421 | 0.02104 | 10/10 |
| −0.40, 0.25, 2.5 | −0.3973, 0.2474, 2.4763 | 0.00378 | 0.02374 | 10/10 |

Thresholds stayed at 0.05 m horizontal and 0.15 m depth. Three fixed viewpoints test scale and signs. Repeated frames at one pose are correlated. This measurement cannot quantify landing accuracy or moving-camera lag.

## Failed run 51836677998

[Workflow](https://github.com/darunr1/AeroDock/actions/runs/51836677998) · [Original artifact (time-limited)](https://github.com/darunr1/AeroDock/actions/runs/51836677998/artifacts/17868820310) · [Preserved evidence](../results/phase2/calibration/51836677998)

Both ROS tests passed. The stream gate received advancing PX4 status, local position, images and calibration data. The three static Gazebo cameras each delivered ten samples. All 30 failed pose estimation.

![Actual gray ground without a marker in the centered camera](../results/phase2/calibration/51836677998/fixture0.png)

The three saved first frames are 1280 × 960. Pixel intensities span 197–202 of 255. OpenCV found zero marker candidates in each frame. The sensor horizontal field of view of 1.74 rad predicts a focal length of about 540 px. The recorded K has fx and fy of 539.94 px and principal point (640,480). The fixture pitch is π/2 down. A visible 0.32 m square at the specified 2–3 m depths should span roughly 58–86 px. The rendered views contained no tag, so the pose solver and coordinate rotation were never reached.

The [spawn client](../results/phase2/calibration/51836677998/spawn.log) received a positive service reply. [Gazebo diagnostics](../results/phase2/calibration/51836677998/diagnostics.txt) then reported that the temporary SDF could not be read. The client unlinked the file when its shell exited. Gazebo processes the [queued create request](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/user_commands/UserCommands.cc) later. The fix sends the full SDF as a protobuf string and polls for the named model before continuing. No lighting, geometry, pose thresholds or success criteria were changed.

The [PX4 GStreamer plugin](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/simulation/gz_plugins/gstreamer/GstCameraSystem.cpp) consumes an existing camera stream for encoded video. Its unavailable NVIDIA encoder and missing software pipeline elements can disrupt compressed streaming. The raw Gazebo-to-ROS path delivered images even while these warnings appeared. That plugin does not load the pad. CI installs the software codecs. The onboard recorder uses received ROS images independently.

## Visible marker, no decoded ID in run 51841558473

[Workflow](https://github.com/darunr1/AeroDock/actions/runs/51841558473) · [Model list](../results/phase2/calibration/51841558473/spawn.log) · [Failed samples](../results/phase2/calibration/51841558473/calibration.csv)

![Raw centered fixture frame after fixing the spawn race](../results/phase2/calibration/51841558473/fixture0.png)

The count remained 0/30 after the pad appeared. The centered black square spans columns 597–682 and rows 437–522. All three 8 × 8 cell patterns matched the ID 0 marker after a quarter turn. The off-center images shifted in the expected directions for an east-facing vehicle. The default OpenCV 4.6 detector returned no ID and a rejected quadrilateral outside the black square. OpenCV 4.10 decoded ID 0 on all three saved frames.

The SITL detector now uses OpenCV's AprilTag quadrilateral finder. The same camera matrix, iterative pose solve, corner reprojection check, coordinate transform and 0.05 m horizontal / 0.15 m depth limits apply. Replaying the three saved frames with [OpenCV 4.6](../results/phase2/calibration/51841558473/replay-4.6.0.csv) and [OpenCV 4.10](../results/phase2/calibration/51841558473/replay-4.10.0.csv) produced matching estimates. The maximum horizontal residual was 0.00421 m and maximum absolute depth residual was 0.02374 m. These figures describe the three saved frames only. The [regression](../ros2_ws/src/padlock/test/test_calibration.py) also checks that the original empty views stay rejected.

## Mounted camera and delivery

In [run 51843723339](https://github.com/darunr1/AeroDock/actions/runs/51843723339), the nominal recording contained four frames with no valid observation during guidance and the recovery recording contained 29 outside the scheduled loss. Replaying these saved JPEGs locally reproduced the misses. A 2× bilinear enlargement let the same quad finder decode all 33. This is a selected set of missed frames. It does not estimate general detection probability. At widths up to 640 px the detector now retries an undecoded frame once, divides the resulting coordinates by two, then applies the same ID, source-pixel geometry, pose and reprojection checks. [Frame 287](../results/phase2/calibration/51843723339/airborne.jpg) provides an airborne regression.

One of seven hosts in [run 51844728820](https://github.com/darunr1/AeroDock/actions/runs/51844728820) produced only [5, 9 and 10 samples](../results/phase2/calibration/51844728820/calibration.csv) before the 45 s deadline. All received poses met the tolerances. That diagnostics job failed before starting flight. The exact transport loss point was unobserved. The static fixture now requests reliable delivery from the ROS bridge. Live flight retains sensor-data QoS and the original freshness limits.
