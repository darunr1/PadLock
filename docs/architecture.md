# Architecture and decision log

The only commanded vehicle in scope is one local PX4 SITL instance in an empty Gazebo world. The pad is static. Physical flight, moving targets and obstacle avoidance are outside this experiment.

```mermaid
flowchart LR
    G[Gazebo X500] -->|image + CameraInfo + clock| B[One-way ROS bridge]
    B --> P[OpenCV tag pose]
    G <-->|simulated dynamics| X[PX4 SITL]
    X -->|DDS attitude| P
    P -->|NED observation| I[Fault injector]
    I --> M[Mission supervisor]
    M -->|bounded velocity or LAND| F[Flight lifecycle]
    X -->|status, position, land detector| F
    F -->|heartbeat, trajectory, commands| X
    F --> T[ticks.csv]
    G -->|model poses| E[Separate truth recorder]
    E --> A[Post-run scoring]
    T --> A
    A --> R[Tables and plots]
```

The [offline plant](../ros2_ws/src/padlock/padlock/offline.py) replaces Gazebo, DDS and PX4 with a level camera, perfect velocity tracking and a simulated terminal procedure. It uses the same [mission logic](../ros2_ws/src/padlock/padlock/mission.py). The offline detector uses the original square-size approximation. The [SITL detector](../ros2_ws/src/padlock/padlock/perception.py) solves for translation from calibrated corners. Verify the second path independently.

## Decisions

| Question | Implementation and tradeoff |
| --- | --- |
| Which coordinate system? | Gazebo world and ROS world convention are ENU in metres. Convert to PX4 NED as (north, east, −up). Body FLU converts to FRD by negating left and up. The control error points **from vehicle to pad**. Logs of vehicle position relative to the pad have the opposite sign. |
| How is pose estimated? | Camera optical coordinates are right, image down, forward depth. The pinned downward mount maps these to body FRD as (−image down, right, depth − 0.10 m). Rotate using PX4's scalar-first FRD-to-NED attitude quaternion. Only a single 36h11 ID 0, 0.32 m black square, is accepted. Check intrinsics, borders, minimum side length, positive depth and corner reprojection. The latest fresh attitude approximates image-time attitude. Fast rotation and sensor lag remain limitations. |
| Which clock? | Image header and bridged Gazebo world clock share simulator seconds. Guided observations must be at most 0.20 s old, finite, nonfuture and nonregressing. A cached frame can serve several ticks only while fresh. A gap over 0.20 s breaks guidance. Only advancing telemetry stamps renew monotonic receipt deadlines. An equal-stamp status still exposes failsafe changes. Outgoing commands use bridged simulator time in microseconds with UXRCE_DDS_SYNCT=0. The [PX4 time setup](https://docs.px4.io/v1.16/en/ros2/user_guide#ros2-nodes-use-the-gazebo-clock-as-time-source) avoids repeated clock resets on slow software rendering. |
| When can the mission start? | In this level fixture, require the landed flag, PX4 preflight approval, valid streams, estimated speed ≤0.15 m/s and tilt ≤3° for 2 continuous simulator seconds. Check again at the arm request. Wait at most 60 wall seconds for startup. The [first paired experiment](flight-log.md) revealed substantial ground velocity and tilt estimate errors on one host. |
| Why bounded P control? | Request **v = e × min(K, 0.60 / ‖e‖)** for nonzero horizontal error e. K is 1.2 per second. Inside 0.08 m for 0.50 s permit 0.30 m/s down. A slower 0.6 per second comparator changes only K. Neither setting estimates wind or compensates actuator latency. |
| How does the mission recover? | From 3 m takeoff, allow 5 s to acquire. During ALIGN or DESCEND an invalid observation commands zero velocity and enters RECOVER. A valid frame restarts alignment dwell. After 2 s without recovery, latch ABORT. The mission timeout is 90 s. Zero velocity is a request, so actual braking distance must be measured separately. |
| Who owns touchdown? | At or below 0.55 m of local height above the starting estimate, while aligned and valid, request PX4 AUTO_LAND. Send zero Offboard velocity during the transition, stop setpoints after mode change, require prior airborne evidence, a new landed sample, and disarm. A supervised abort can also request AUTO_LAND, but stays ABORT. An acknowledgement alone never completes a mission. |
| What if communications fail? | Prestream velocity mode for at least 1.25 simulator seconds, request Offboard and check actual mode before requesting arm. Stop heartbeats on loss of estimator state, mode, readiness, timing or height reference. The launcher requests COM_OF_LOSS_T=1 and COM_OBL_RC_ACT=4 (Land). The [DDS cut](flight-log.md) produced PX4 failsafe, landing and disarm messages. A disconnected controller cannot assert touchdown. |

The [ROS adapter](../ros2_ws/src/padlock/padlock/sitl.py) checks a local SITL process, simulation namespace, Gazebo partition and discovery configuration before creating command publishers. These guard against setup mistakes. Use an isolated test host with no aircraft, telemetry radios, MAVLink forwarding or other simulators connected. The ROS domain and localhost discovery are not authentication.

[PX4 Offboard requirements](https://docs.px4.io/v1.16/en/flight_modes/offboard) specify a heartbeat above 2 Hz for over a second before entry. The target here is about 20 Hz. [Pinned camera mount](https://github.com/PX4/PX4-gazebo-models/blob/e05f4312d3f28aa621157610584a4870406cb6d3/models/x500_mono_cam_down/model.sdf) and [sensor](https://github.com/PX4/PX4-gazebo-models/blob/e05f4312d3f28aa621157610584a4870406cb6d3/models/mono_cam/model.sdf) define the nominal geometry. The camera bridge supplies the actual K matrix.

## Evidence boundary

[Gazebo truth](../simulation/truth.py) records timestamped ENU model positions in a separate process. Only [post-run analysis](../ros2_ws/src/padlock/padlock/benchmark.py) joins them to mission logs. The launcher checks that the recorder produces data before starting. No world position, initial offset or pad coordinate enters the guidance law. The case definition supplies the fault schedule. Save raw attempts even when a gate fails.
