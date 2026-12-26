# Changelog

## 0.1.1
The `v0.1.0` tag already contains the code for the items below; 0.1.1 is the first version that lists them.

- Ground-truth PGM files with header comments can be read, and spaces inside the yaml `origin` brackets are accepted.
- `core.ate_rpe`: ATE and RPE (RMSE) of two time-matched 2-D paths, with optional rigid alignment. Also used by `--ate`.
- `--ate`: ATE and RPE of `map->odom` x `odom->base_link` against `/ground_truth` (`--ate-no-align` keeps frame errors). Tested on synthetic arrays only; the bag reading path has not been run.
- `--align`: rigid ICP fit of the SLAM wall cells to the truth before scoring, printing the shift and rotation.
- `--free-check`: share of known-free truth cells that hold a SLAM wall cell.
- `--plot PNG`: overlay of SLAM wall cells on the true walls (within 10 cm, 10-50 cm, ghost cells), with a test and the maze example in the README.
- `--json`: one JSON line with every metric and the verdict.
- `complete10_pct`: percent of true wall cells with a SLAM wall cell within 10 cm (the recall side; printed as a separate line).
- README: "Tested with rosnav" section with the maze result.

## 0.1.0
- First release: `python3 -m slam_score BAG --truth-pgm ... --truth-yaml ...` scores the last `/map` in a rosbag2 against true walls (% within 10 cm, mean/median distance, ghost cells over 0.5 m and 1 m), reports travelled distance from `/ground_truth` and the longest `map->odom` gap, and exits 0 only if every threshold passes. Unit-tested on synthetic grids; used once on a Gazebo maze run with 3D-lidar RTAB-Map (86% within 10 cm, 281 ghost cells over 0.5 m).
