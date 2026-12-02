"""Command line: python -m slam_score BAG --truth-pgm T.pgm --truth-yaml T.yaml [thresholds]"""
from __future__ import annotations

import argparse
import sys

from .core import grid_points, max_gap, overlay_plot, path_length, truth_points, wall_metrics


def main(argv=None):
    ap = argparse.ArgumentParser(prog='slam_score', description=__doc__)
    ap.add_argument('bag', help='rosbag2 directory with /map, /ground_truth (nav_msgs/Odometry) and /tf')
    ap.add_argument('--truth-pgm', required=True)
    ap.add_argument('--truth-yaml', required=True)
    ap.add_argument('--min-travel', type=float, default=10.0, help='m of ground-truth path; less = INVALID')
    ap.add_argument('--wall-pct', type=float, default=70.0, help='min %% of SLAM wall cells within 10 cm of a true wall')
    ap.add_argument('--max-ghost', type=int, default=None, help='max wall cells > 0.5 m from any true wall')
    ap.add_argument('--max-gap', type=float, default=2.0, help='max seconds between map->odom updates')
    ap.add_argument('--plot', metavar='PNG', help='also write an overlay picture (needs matplotlib)')
    a = ap.parse_args(argv)
    import rosbag2_py
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    last_map, gt, mo = None, [], []
    while r.has_next():
        tp, d, ns = r.read_next()
        if tp == '/map':
            last_map = d
        elif tp == '/ground_truth':
            p = deserialize_message(d, Odometry).pose.pose.position
            gt.append((p.x, p.y))
        elif tp == '/tf':
            if any(t.header.frame_id == 'map' and t.child_frame_id == 'odom' for t in deserialize_message(d, TFMessage).transforms):
                mo.append(ns / 1e9)
    if last_map is None:
        sys.exit('no /map in the bag')
    m = deserialize_message(last_map, OccupancyGrid)
    pts = grid_points(m.data, m.info.width, m.info.height, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)
    truth = truth_points(a.truth_pgm, a.truth_yaml)
    wm = wall_metrics(pts, truth)
    if a.plot:
        overlay_plot(pts, truth, a.plot)
    travel, gap = path_length(gt), max_gap(mo)
    print(f"walls within 10 cm {wm['within10_pct']:.0f}%  mean {wm['mean_cm']:.1f} cm  median {wm['median_cm']:.1f} cm  "
          f"ghost >0.5 m {wm['ghost_05']}  >1 m {wm['ghost_1']}  travel {travel:.1f} m  longest map->odom gap {gap:.2f} s")
    ok = (wm['within10_pct'] >= a.wall_pct and travel >= a.min_travel and gap < a.max_gap
          and (a.max_ghost is None or wm['ghost_05'] <= a.max_ghost))
    print('PASS' if ok else 'FAIL' if travel >= a.min_travel else 'INVALID (travel too short)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
