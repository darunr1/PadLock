# AeroDock

A simulated quadrotor uses an AprilTag to align over a stationary pad. When the observation expires, the supervisor stops requesting descent. A landing request and a confirmed touchdown are separate events.

AeroDock was previously called PadLock. The Python and ROS 2 packages still use `padlock`, as do the ROS topic names.

**Verified in Gazebo** · PX4 and camera streams passed the ROS readiness check. All 30 [1280 × 960 stationary calibration frames](docs/calibration.md) passed at three known offsets. Maximum horizontal pose error was 0.00421 m. The landing and fault benchmarks in the next section use a separate offline simulator. Physical flight and hardware tests are outside this project.

## Measured offline results

| Controller | Nominal landings | Fault checks | Landings during fault cases | Median nominal time |
|---|---:|---:|---:|---:|
| Feedback, gain 1.2 s⁻¹ | 10/10 | 5/5 | 4/5 | 17.30 s |
| Baseline, gain 0.6 s⁻¹ | 10/10 | 5/5 | 4/5 | 19.10 s |

The primary controller requested descent on **0 of 103 invalid guidance ticks**. Four interruptions ended in recovery. The three-second interruption exceeded the two-second recovery budget and triggered the expected abort. Median nominal horizontal error was 0.000052 m in the idealized plant. Perfect velocity tracking and a synthetic camera make that residual unsuitable for estimating PX4 or aircraft accuracy.

![Measured offline error, trajectories, state timeline and outcomes](results/phase2/offline/performance.png)

[Experiment report](docs/experiments.md) · [All 30 trials](results/phase2/offline/trials.csv) · [Raw logs](results/phase2/offline/ticks.zip) · [Original M0 run](results/phase2/m0/README.md)

## Reproduce the experiment

For a fresh checkout, run these commands in PowerShell or Bash.

```sh
git clone --branch main https://github.com/darunr1/AeroDock.git
cd AeroDock
```

From the repository root, use Python 3.12 and an isolated environment. Choose the block for your shell.

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
.\scripts\offline.cmd .\.venv\Scripts\python.exe
$env:PYTHONPATH = "ros2_ws\src\padlock"
.\.venv\Scripts\python.exe -m padlock.benchmark
```

```bash
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
export PYTHONPATH=ros2_ws/src/padlock
python -m ruff check ros2_ws/src/padlock scripts simulation
python -m pytest -q -m "not sitl"
python -m padlock.offline
python -m padlock.benchmark
```

The original regression writes results/offline and replaces matching files. The paired benchmark creates a new UTC directory with a manifest, trials, metrics, zipped tick records and a performance graph. Use `--output results/my-run` to choose a new directory. [Offline CI](https://github.com/darunr1/AeroDock/actions/workflows/offline.yml) runs these checks separately from SITL.

Run `python scripts/check_links.py` to check local documentation and workflow links without contacting external services.

## How the system works

The detector estimates pad translation from 36h11 ID 0. The supervisor bounds horizontal velocity, requires sustained alignment and handles stale observations. In SITL, the adapter uses PX4 attitude and local height, requests Offboard and hands terminal landing to PX4. An independent recorder supplies Gazebo model poses to post-run analysis only.

[Architecture and decisions](docs/architecture.md) · [Supervisor](ros2_ws/src/padlock/padlock/mission.py) · [Flight lifecycle](ros2_ws/src/padlock/padlock/flight.py) · [Attribution](docs/attribution.md)

## Linux simulation

Use the [Ubuntu 24.04 setup](docs/sitl.md) in a separate shell. The pinned stack uses ROS 2 Jazzy, Gazebo Harmonic, PX4 v1.16.0, matched px4_msgs and Micro XRCE-DDS Agent v2.4.3. Keep aircraft and radios disconnected. After building and sourcing the ROS overlay, run each gate separately.

```bash
python3 scripts/doctor.py
python3 -m pytest -q -m sitl
python3 scripts/sitl.py calibrate
python3 scripts/sitl.py nominal_01
python3 scripts/sitl.py suite
```

Review evidence at each gate using the [test plan](docs/validation.md). In the [first paired SITL campaign](docs/flight-log.md#first-paired-campaign), the primary controller passed 6/10 nominal cases and 5/5 fault checks, below the 9/10 nominal target. The [nominal and recovery videos](docs/demo.md) show separate diagnostic flights outside the scored campaign.
