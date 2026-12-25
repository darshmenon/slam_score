# slam_score

Scores a recorded SLAM run (rosbag2) against the true walls, offline. Built after a live probe froze mid-run and a good 3D map was reported as a 55% failure: the probe's reference map was missing most walls. The true score of that map was 86%.

```bash
python3 -m slam_score BAG --truth-pgm truth.pgm --truth-yaml truth.yaml --max-ghost 138
```

Reads `/map` (last message), `/ground_truth` (`nav_msgs/Odometry`) and `/tf` from the bag. Reports:

- % of SLAM wall cells within 10 cm of a true wall, plus mean and median distance
- percent of true wall cells that have a SLAM wall cell within 10 cm (completeness); `--json` prints everything as one JSON line; `--align` first fits the map to the truth with rigid ICP (use it when the map frame is offset); `--ate` adds the trajectory error (ATE and RPE) of `map->odom` x `odom->base_link` against `/ground_truth` (message handling tested on synthetic arrays only, bag path not run); `--free-check` reports how many known-free truth cells hold a SLAM wall cell
- ghost cells: wall cells more than 0.5 m and more than 1 m from any true wall
- travelled distance from ground truth (below `--min-travel` the run is INVALID, not FAIL)
- longest gap between `map->odom` updates

Add `--plot out.png` to also draw the overlay below (needs matplotlib). Exit 0 only if every threshold passes. Thresholds are arguments: declare them before the run.

![SLAM wall cells against true walls: blue within 10 cm, orange 10-50 cm, red ghost cells](docs/maze_overlay.png)

The picture shows the real defect: the walls the robot saw are sharp (blue), and the 281 red ghost cells are scattered clusters, mostly in unexplored space and outside the walls, not a blur.

## Tested with rosnav
Run on a Gazebo maze (3D lidar, RTAB-Map, headless) from the [rosnav](https://github.com/darshmenon/rosnav) project: 600 s run, 12.5 m travelled.

| Check | Result |
|---|---|
| Wall cells within 10 cm of a true wall | 86% (median 3.5 cm, mean 19.8 cm) |
| Ghost cells over 0.5 m / over 1 m from any wall | 281 / 195 |
| Longest `map->odom` gap | 0.06 s |

Re-run 2026-12-19 on the recorded bag itself (`/home/asimov/overnight/slam3d_live/rec/bag`, 217 s, `/map` `/ground_truth` `/tf`, truth `truth_maze.pgm`): the same numbers came out (86%, mean 19.8 cm, median 3.5 cm, ghost 281 / 195, travel 12.5 m, longest `map->odom` gap 0.06 s, PASS). Only this one bag was available; no other recorded run was scored.

The same map had been scored 55% by a live probe whose reference map was missing most walls; this tool gave the 86% and showed the real defect was ghost cells, not blur. A config change meant to remove the ghost cells has not been confirmed yet. Only the last 217 s of that run were recorded, and it is one run in one world.

## Limits
- The truth map must be in the same frame as `/map` (same origin and spawn), or pass `--align`. A truth map from [nav_explore_eval](https://github.com/darshmenon/nav_explore_eval) `truth-from-world` is in the Gazebo world frame, so use `--align` when the robot did not spawn at the world origin.
- Scores wall cells; `--ate` and `--free-check` add pose error and a free-space check.
- Needs ROS 2 (`rosbag2_py`) for the command line; the helpers in `slam_score.core` need only numpy and scipy.
- Tested on synthetic grids. One real use so far: a Gazebo maze with a 3D-lidar RTAB-Map run.
- Tested on: 2026-12-20, one saved rosnav Gazebo maze bag (3D-lidar RTAB-Map, 692 s, `/map` `/ground_truth` `/tf`) scored against rosnav's saved `map_maze` map as truth, default settings: FAIL (44% of walls within 10 cm, median 11.9 cm, 787 ghost cells over 0.5 m). That truth map was saved from a SLAM run, not drawn from the world geometry, so the FAIL says little about the SLAM run itself. Simulated robot only.

Apache-2.0.

## Works well with

| Repo | How |
|---|---|
| [slam_doctor](https://github.com/darshmenon/slam_doctor) | live health while running |
| [run_hygiene](https://github.com/darshmenon/run_hygiene) | pass rules |
| [lio-vio-fusion-tools](https://github.com/darshmenon/lio-vio-fusion-tools) | bag to TUM and evo scoring |
| [nav_explore_eval](https://github.com/darshmenon/nav_explore_eval) | exploration scoring |
| [rosnav](https://github.com/darshmenon/rosnav) | uses or checks this repo |

More robotics tools and stacks: [github.com/darshmenon](https://github.com/darshmenon?tab=repositories). If this helps you, a star on the repos you use is appreciated.
