# M0 reproduction

Windows, 2026-12-25 CST. Clean main at 8c67b52133017f1b2292c1284a521a6e2be8cca2, equal to origin/main. Used the existing isolated Python 3.12.16 with NumPy 1.26.4, OpenCV headless 4.10.0.84 and pytest 8.4.2. Ran before changing controller or simulator code, with PYTHONPATH set to ros2_ws/src/padlock. Preserved the original ignored results/offline directory.

```text
python -m pytest -q
..........................                                               [100%]
26 passed in 1.60s

python -m padlock.offline --output results/phase2/m0
Offline only | 10/10 nominal touchdowns
Median successful error: 0.0001 m
align_short COMPLETE PASS
align_long COMPLETE PASS
descent_short COMPLETE PASS
descent_long COMPLETE PASS
descent_timeout ABORT PASS
results\phase2\m0\summary.csv
```

[All 15 outcomes](summary.csv) are synthetic. The CLI rounds the median of rounded per-run errors. The timeout case retains its last horizontal separation for backward compatibility. It did not touch down.

`wsl.exe --list --verbose` reported "The Windows Subsystem for Linux is not installed." The current process is non-administrative. Docker, ROS 2, Gazebo and MicroXRCEAgent were absent from PATH. GitHub Desktop's bundled Git and the PadLock venv were available outside PATH.
