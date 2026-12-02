# Contributing

- The scoring helpers live in `slam_score/core.py` and are pure numpy/scipy: add a test in `tests/test_core.py` with a small synthetic grid, no ROS needed.
- The command line (`slam_score/cli.py`) reads rosbag2 and needs ROS 2; keep bag reading out of `core.py`.
- Run `python3 -m pytest tests -q` before sending a change. One-line commit messages, no prefixes.
- Thresholds are arguments on purpose: declare them before a run and do not change them after seeing the result.
