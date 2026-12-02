# Changelog

## Unreleased
- `--plot PNG`: overlay of SLAM wall cells on the true walls (within 10 cm, 10-50 cm, ghost cells), with a test and the maze example in the README.
- README: "Tested with rosnav" section with the maze result.

## 0.1.0
- First release: `python3 -m slam_score BAG --truth-pgm ... --truth-yaml ...` scores the last `/map` in a rosbag2 against true walls (% within 10 cm, mean/median distance, ghost cells over 0.5 m and 1 m), reports travelled distance from `/ground_truth` and the longest `map->odom` gap, and exits 0 only if every threshold passes. Unit-tested on synthetic grids; used once on a Gazebo maze run with 3D-lidar RTAB-Map (86% within 10 cm, 281 ghost cells over 0.5 m).
