"""Command line: python -m slam_score BAG --truth-pgm T.pgm --truth-yaml T.yaml [thresholds]"""
from __future__ import annotations

import argparse
import json
import sys

import numpy as np

from .core import ate_rpe, estimated_path, match_truth, free_space_metrics, grid_points, icp_align, truth_free_points, max_gap, overlay_plot, path_length, truth_points, wall_metrics


def _yaw(q):
    return float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def trajectory_error(map_odom, odom_base, gt_t, gt_xy, delta=10, align=True):
    """ATE and RPE of the path map->odom * odom->base_link against /ground_truth. Pure function on arrays so it can be
    tested without a bag. Returns the ate_rpe dict, or None when there is too little overlap."""
    if len(odom_base) < 2 or len(gt_t) < 2:
        return None
    t, est = estimated_path(map_odom, odom_base)
    keep, truth = match_truth(t, gt_t, gt_xy)
    if keep.sum() < 2:
        return None
    return ate_rpe(est[keep], truth, delta=delta, align=align)


def shared_report(wm, travel, gap, ok, a):
    """Findings for the shared doctor schema (ros2-doctor-tools/docs/json_schema.md), from the score and the limits."""
    from . import _doctor_json as dj
    items = []
    if travel < a.min_travel:
        items.append(('ERROR', 'TRAVEL_TOO_SHORT', f'ground truth path {travel:.1f} m < {a.min_travel:g} m: score is INVALID',
                      dict(travel_m=travel, min_travel_m=a.min_travel)))
    if wm['within10_pct'] < a.wall_pct:
        items.append(('ERROR', 'WALLS_OFF_TRUTH', f"only {wm['within10_pct']:.0f}% of wall cells within 10 cm of a true wall (< {a.wall_pct:g}%)",
                      dict(within10_pct=wm['within10_pct'], min_pct=a.wall_pct)))
    if a.max_ghost is not None and wm['ghost_05'] > a.max_ghost:
        items.append(('ERROR', 'GHOST_WALLS', f"{wm['ghost_05']} wall cells > 0.5 m from any true wall (> {a.max_ghost})",
                      dict(ghost_05=wm['ghost_05'], max_ghost=a.max_ghost)))
    if gap >= a.max_gap:
        items.append(('ERROR', 'MAP_ODOM_GAP', f'map->odom stopped for {gap:.1f} s (>= {a.max_gap:g} s)',
                      dict(max_map_odom_gap_s=gap, limit_s=a.max_gap)))
    if not items:
        items.append(('OK', 'SLAM_SCORE_PASS', 'map matches the ground truth within the limits',
                      dict(within10_pct=wm['within10_pct'], travel_m=travel)))
    return dj.shared_fields('slam_score', dj.pkg_version('slam_score'),
                            [dj.finding(c, lv, m, e) for lv, c, m, e in items], 0 if ok else 1)


def main(argv=None):
    ap = argparse.ArgumentParser(prog='slam_score', description=__doc__)
    ap.add_argument('bag', help='rosbag2 directory with /map, /ground_truth (nav_msgs/Odometry) and /tf')
    ap.add_argument('--truth-pgm', required=True)
    ap.add_argument('--truth-yaml', required=True)
    ap.add_argument('--min-travel', type=float, default=10.0, help='m of ground-truth path; less = INVALID')
    ap.add_argument('--wall-pct', type=float, default=70.0, help='min %% of SLAM wall cells within 10 cm of a true wall')
    ap.add_argument('--max-ghost', type=int, default=None, help='max wall cells > 0.5 m from any true wall')
    ap.add_argument('--max-gap', type=float, default=2.0, help='max seconds between map->odom updates')
    ap.add_argument('--align', action='store_true', help='fit the SLAM wall cells to the truth with rigid ICP first (use when the map frame is offset)')
    ap.add_argument('--free-check', action='store_true', help='also report the share of known-free truth cells that hold a SLAM wall cell')
    ap.add_argument('--ate', action='store_true', help='also report ATE and RPE of map->odom * odom->base_link against /ground_truth (needs those in /tf); evo is the full tool')
    ap.add_argument('--ate-no-align', action='store_true', help='with --ate: do not fit the path to the truth first, so a frame offset counts as error')
    ap.add_argument('--json', action='store_true', help='print one JSON line instead of the text lines')
    ap.add_argument('--plot', metavar='PNG', help='also write an overlay picture (needs matplotlib)')
    a = ap.parse_args(argv)
    import rosbag2_py
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id=''), rosbag2_py.ConverterOptions('', ''))
    last_map, gt, mo = None, [], []
    gt_t, ob, mo_pose = [], [], []
    while r.has_next():
        tp, d, ns = r.read_next()
        if tp == '/map':
            last_map = d
        elif tp == '/ground_truth':
            p = deserialize_message(d, Odometry).pose.pose.position
            gt.append((p.x, p.y))
            gt_t.append(ns / 1e9)
        elif tp == '/tf':
            for t in deserialize_message(d, TFMessage).transforms:
                row = (ns / 1e9, t.transform.translation.x, t.transform.translation.y, _yaw(t.transform.rotation))
                if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                    mo.append(ns / 1e9)
                    mo_pose.append(row)
                elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                    ob.append(row)
    if last_map is None:
        sys.exit('no /map in the bag')
    m = deserialize_message(last_map, OccupancyGrid)
    pts = grid_points(m.data, m.info.width, m.info.height, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y)
    truth = truth_points(a.truth_pgm, a.truth_yaml)
    extra = {}
    if a.align:
        pts, R, tv, r0, r1 = icp_align(pts, truth)
        extra['align'] = dict(rms_before_m=r0, rms_after_m=r1, shift_m=[float(tv[0]), float(tv[1])],
                              rotation_deg=float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))))
    wm = wall_metrics(pts, truth)
    if a.ate:
        te = trajectory_error(mo_pose, ob, gt_t, gt, align=not a.ate_no_align)
        extra['ate'] = te if te else dict(error='no overlap between odom->base_link and /ground_truth')
    if a.free_check:
        extra['free'] = free_space_metrics(pts, truth_free_points(a.truth_pgm, a.truth_yaml), truth, m.info.resolution)
    if a.plot:
        overlay_plot(pts, truth, a.plot)
    travel, gap = path_length(gt), max_gap(mo)
    ok = (wm['within10_pct'] >= a.wall_pct and travel >= a.min_travel and gap < a.max_gap
          and (a.max_ghost is None or wm['ghost_05'] <= a.max_ghost))
    verdict = 'PASS' if ok else 'FAIL' if travel >= a.min_travel else 'INVALID'
    if a.json:
        print(json.dumps(dict(wm, **extra, travel_m=travel, max_map_odom_gap_s=gap, verdict=verdict,
                              **shared_report(wm, travel, gap, ok, a))))
        return 0 if ok else 1
    if 'align' in extra:
        al = extra['align']
        print(f"aligned with ICP: rms {al['rms_before_m']:.3f} -> {al['rms_after_m']:.3f} m, shift {al['shift_m'][0]:.2f},{al['shift_m'][1]:.2f} m, rotation {al['rotation_deg']:.1f} deg")
    if 'free' in extra:
        print(f"SLAM wall cells in known-free space: {extra['free']['occupied_in_free']} of {extra['free']['free_cells']} cells ({extra['free']['occupied_in_free_pct']:.1f}%)")
    if 'ate' in extra:
        te = extra['ate']
        print(f"ATE {te['ate_rmse_m']:.3f} m, RPE {te['rpe_rmse_m']:.3f} m over {te['rpe_delta']} samples ({te['n']} poses)" if 'ate_rmse_m' in te else f"ATE not computed: {te['error']}")
    print(f"truth walls covered within 10 cm {wm['complete10_pct']:.0f}%")
    print(f"walls within 10 cm {wm['within10_pct']:.0f}%  mean {wm['mean_cm']:.1f} cm  median {wm['median_cm']:.1f} cm  "
          f"ghost >0.5 m {wm['ghost_05']}  >1 m {wm['ghost_1']}  travel {travel:.1f} m  longest map->odom gap {gap:.2f} s")
    print('INVALID (travel too short)' if verdict == 'INVALID' else verdict)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
