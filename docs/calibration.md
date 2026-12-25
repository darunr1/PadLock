# Stationary camera investigation

## Failed run 51836677998

[Workflow](https://github.com/darunr1/PadLock/actions/runs/51836677998) · [Original artifact](https://github.com/darunr1/PadLock/actions/runs/51836677998/artifacts/17868820310) · [Preserved evidence](../results/phase2/calibration/51836677998)

Both ROS tests passed. The stream gate received advancing PX4 status, local position, images and calibration data. The three static Gazebo cameras each delivered ten samples. All 30 failed pose estimation.

![Actual gray ground without a marker in the centered camera](../results/phase2/calibration/51836677998/fixture0.png)

The three saved first frames are 1280 × 960. Pixel intensities span 197–202 of 255. OpenCV found zero marker candidates in each frame. The sensor horizontal field of view of 1.74 rad predicts a focal length of about 540 px. The recorded K has fx and fy of 539.94 px and principal point (640,480). The fixture pitch is π/2 down. A visible 0.32 m square at the specified 2–3 m depths should span roughly 58–86 px. The rendered views contained no tag, so the pose solver and coordinate rotation were never reached.

The [spawn client](../results/phase2/calibration/51836677998/spawn.log) received a positive service reply. [Gazebo diagnostics](../results/phase2/calibration/51836677998/diagnostics.txt) then reported that the temporary SDF could not be read. The client unlinked the file when its shell exited. Gazebo processes the [queued create request](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/user_commands/UserCommands.cc) later. The fix sends the full SDF as a protobuf string and polls for the named model before continuing. No lighting, geometry, pose thresholds or success criteria were changed.

The [PX4 GStreamer plugin](https://github.com/PX4/PX4-Autopilot/blob/v1.16.0/src/modules/simulation/gz_plugins/gstreamer/GstCameraSystem.cpp) consumes an existing camera stream for encoded video. Its unavailable NVIDIA encoder and missing software pipeline elements can disrupt compressed streaming. The raw Gazebo-to-ROS path delivered images even while these warnings appeared. That plugin does not load the pad. CI installs the software codecs. The onboard recorder uses received ROS images independently.
