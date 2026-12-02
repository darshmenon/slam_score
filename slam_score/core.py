"""slam_score: score a recorded SLAM run against known true walls, independent of any live probe.

Pure helpers (numpy/scipy only). Bag reading needs ROS 2 (rosbag2_py) and lives in cli.py."""
from __future__ import annotations

import re

import numpy as np


def wall_metrics(slam_pts, true_pts):
    """slam_pts, true_pts: (N,2) metres in the same frame. Distance of each SLAM wall cell to the nearest true wall cell."""
    from scipy.spatial import cKDTree
    d = cKDTree(np.asarray(true_pts, float)).query(np.asarray(slam_pts, float))[0]
    return dict(n=int(len(d)), within10_pct=float(100 * np.mean(d < 0.10)), mean_cm=float(100 * d.mean()),
                median_cm=float(100 * np.median(d)), ghost_05=int(np.sum(d > 0.5)), ghost_1=int(np.sum(d > 1.0)))


def path_length(xy):
    xy = np.asarray(xy, float)
    return float(np.sum(np.linalg.norm(np.diff(xy, axis=0), axis=1))) if len(xy) > 1 else 0.0


def max_gap(stamps):
    s = np.sort(np.asarray(stamps, float))
    return float(np.max(np.diff(s))) if len(s) > 1 else float('inf')


def grid_points(data, width, height, res, ox, oy, occ=65):
    """Occupied cells (>= occ) of a row-major occupancy grid -> (N,2) metres."""
    g = np.array(data, np.int8).reshape(height, width)
    ys, xs = np.nonzero(g >= occ)
    return np.stack([ox + (xs + .5) * res, oy + (ys + .5) * res], 1)


def truth_points(pgm_path, yaml_path):
    """True wall cells (dark pixels) from a ground-truth map image + map yaml (resolution, origin)."""
    raw = open(pgm_path, 'rb').read()
    mm = re.match(rb'P5\s+(\d+)\s+(\d+)\s+(\d+)\s', raw)
    w, h = int(mm[1]), int(mm[2])
    px = np.frombuffer(raw[mm.end():mm.end() + w * h], np.uint8).reshape(h, w)[::-1]
    y = open(yaml_path).read()
    ox, oy = map(float, re.search(r'origin:\s*\[([-\d.eE+]+),\s*([-\d.eE+]+)', y).groups())
    res = float(re.search(r'resolution:\s*([\d.eE+-]+)', y).group(1))
    ty, tx = np.nonzero(px < 50)
    return np.stack([ox + (tx + .5) * res, oy + (ty + .5) * res], 1)
