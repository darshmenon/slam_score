# slam_score

Scores a recorded SLAM run (rosbag2) against the true walls, offline. Built after a live probe froze mid-run and a good 3D map was reported as a 55% failure: the probe's reference map was missing most walls. The true score of that map was 86%.

```bash
python3 -m slam_score BAG --truth-pgm truth.pgm --truth-yaml truth.yaml --max-ghost 138
```

Reads `/map` (last message), `/ground_truth` (`nav_msgs/Odometry`) and `/tf` from the bag. Reports:

- % of SLAM wall cells within 10 cm of a true wall, plus mean and median distance
- ghost cells: wall cells more than 0.5 m and more than 1 m from any true wall
- travelled distance from ground truth (below `--min-travel` the run is INVALID, not FAIL)
- longest gap between `map->odom` updates

Exit 0 only if every threshold passes. Thresholds are arguments: declare them before the run.

## Limits
- The truth map must be in the same frame as `/map` (same origin and spawn). It does not align the two.
- Wall cells only; no pose error, no free-space check.
- Needs ROS 2 (`rosbag2_py`) for the command line; the helpers in `slam_score.core` need only numpy and scipy.
- Tested on synthetic grids. One real use so far: a Gazebo maze with a 3D-lidar RTAB-Map run.

Apache-2.0.
