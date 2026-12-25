"""slam_score: score a recorded SLAM run against known true walls, independent of any live probe.

Pure helpers (numpy/scipy only). Bag reading needs ROS 2 (rosbag2_py) and lives in cli.py."""
from __future__ import annotations

import re

import numpy as np


def wall_metrics(slam_pts, true_pts):
    """slam_pts, true_pts: (N,2) metres in the same frame. Distance of each SLAM wall cell to the nearest true wall cell."""
    from scipy.spatial import cKDTree
    d = cKDTree(np.asarray(true_pts, float)).query(np.asarray(slam_pts, float))[0]
    back = cKDTree(np.asarray(slam_pts, float)).query(np.asarray(true_pts, float))[0]   # true wall -> nearest SLAM cell
    return dict(n=int(len(d)), complete10_pct=float(100 * np.mean(back < 0.10)), within10_pct=float(100 * np.mean(d < 0.10)), mean_cm=float(100 * d.mean()),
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


def _read_truth(pgm_path, yaml_path):
    """Binary PGM pixels (row 0 = lowest y) and the map yaml's resolution and origin. PGM header comments are allowed
    (GIMP and some map savers write one)."""
    raw = open(pgm_path, 'rb').read()
    sep = rb'(?:\s|#[^\n]*\n)+'
    mm = re.match(rb'P5' + sep + rb'(\d+)' + sep + rb'(\d+)' + sep + rb'(\d+)\s', raw)
    if not mm:
        raise ValueError(f'{pgm_path}: not a binary PGM (P5)')
    w, h = int(mm[1]), int(mm[2])
    px = np.frombuffer(raw[mm.end():mm.end() + w * h], np.uint8).reshape(h, w)[::-1]
    y = open(yaml_path).read()
    ox, oy = map(float, re.search(r'origin:\s*\[\s*([-\d.eE+]+),\s*([-\d.eE+]+)', y).groups())
    res = float(re.search(r'resolution:\s*([\d.eE+-]+)', y).group(1))
    return px, res, ox, oy


def truth_points(pgm_path, yaml_path):
    """True wall cells (dark pixels) from a ground-truth map image + map yaml (resolution, origin)."""
    px, res, ox, oy = _read_truth(pgm_path, yaml_path)
    ty, tx = np.nonzero(px < 50)
    return np.stack([ox + (tx + .5) * res, oy + (ty + .5) * res], 1)


def truth_free_points(pgm_path, yaml_path):
    """Known-free cells (light pixels, > 250) of the ground-truth image, in the same form as truth_points."""
    px, res, ox, oy = _read_truth(pgm_path, yaml_path)
    ty, tx = np.nonzero(px > 250)
    return np.stack([ox + (tx + .5) * res, oy + (ty + .5) * res], 1)


def free_space_metrics(slam_pts, free_pts, true_wall_pts, res, margin=0.2):
    """Fraction of known-free truth cells (at least `margin` m from any true wall, so small misalignment at
    walls is not counted) that hold a SLAM occupied cell. Returns dict(free_cells, occupied_in_free, occupied_in_free_pct)."""
    from scipy.spatial import cKDTree
    free = np.asarray(free_pts, float)
    if len(free) == 0:
        return dict(free_cells=0, occupied_in_free=0, occupied_in_free_pct=0.0)
    free = free[cKDTree(np.asarray(true_wall_pts, float)).query(free)[0] >= margin]
    if len(free) == 0:
        return dict(free_cells=0, occupied_in_free=0, occupied_in_free_pct=0.0)
    d = cKDTree(np.asarray(slam_pts, float)).query(free)[0]
    n = int(np.sum(d <= res / 2 * 1.5))
    return dict(free_cells=int(len(free)), occupied_in_free=n, occupied_in_free_pct=float(100 * n / len(free)))


def icp_align(slam_pts, true_pts, iters=30, max_dist=1.0):
    """Rigid 2-D ICP of SLAM wall cells onto the true walls. Returns (aligned_points, R, t, rms_before, rms_after).
    Pairs farther than max_dist are ignored each round so ghost cells do not pull the fit."""
    from scipy.spatial import cKDTree
    s0 = np.asarray(slam_pts, float)
    tree = cKDTree(np.asarray(true_pts, float))
    tp = np.asarray(true_pts, float)
    R, t, cur = np.eye(2), np.zeros(2), s0.copy()
    rms0 = float(np.sqrt(np.mean(tree.query(s0)[0] ** 2)))
    for _ in range(iters):
        d, i = tree.query(cur)
        m = d < max_dist
        if m.sum() < 3:
            break
        a, b = cur[m], tp[i[m]]
        ca, cb = a.mean(0), b.mean(0)
        U, _, Vt = np.linalg.svd((a - ca).T @ (b - cb))
        Ri = Vt.T @ U.T
        if np.linalg.det(Ri) < 0:
            Vt[-1] *= -1
            Ri = Vt.T @ U.T
        ti = cb - Ri @ ca
        cur = cur @ Ri.T + ti
        R, t = Ri @ R, Ri @ t + ti
        if np.linalg.norm(ti) < 1e-6 and abs(Ri[1, 0]) < 1e-7:
            break
    return cur, R, t, rms0, float(np.sqrt(np.mean(tree.query(cur)[0] ** 2)))


def ate_rpe(est_xy, gt_xy, delta=10, align=True):
    """Absolute trajectory error (RMSE, m) and relative pose error (RMSE of translation over `delta` samples, m) between
    two already time-matched (N,2) paths. With align=True the estimate is first fitted to the truth with a rigid 2-D
    transform (Umeyama without scale), as evo's `--align` does. Pure numpy; for the full TUM-style tools use evo."""
    e, g = np.asarray(est_xy, float), np.asarray(gt_xy, float)
    if len(e) != len(g) or len(e) < 2:
        raise ValueError('need two paths of the same length, at least 2 points')
    if align:
        ce, cg = e.mean(0), g.mean(0)
        U, _, Vt = np.linalg.svd((e - ce).T @ (g - cg))
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = Vt.T @ U.T
        e = (e - ce) @ R.T + cg
    ate = float(np.sqrt(np.mean(np.sum((e - g) ** 2, axis=1))))
    k = min(max(1, int(delta)), len(e) - 1)
    err = (e[k:] - e[:-k]) - (g[k:] - g[:-k])
    rpe = float(np.sqrt(np.mean(np.sum(err ** 2, axis=1))))
    return dict(ate_rmse_m=ate, rpe_rmse_m=rpe, rpe_delta=k, n=int(len(e)))


def _interp_pose(series, t):
    """Linear pose (x, y, yaw) at time t from rows (t, x, y, yaw), clamped at the ends; yaw is interpolated unwrapped."""
    a = np.asarray(series, float)
    yaw = np.unwrap(a[:, 3])
    return np.interp(t, a[:, 0], a[:, 1]), np.interp(t, a[:, 0], a[:, 2]), np.interp(t, a[:, 0], yaw)


def estimated_path(map_odom, odom_base, times=None):
    """The SLAM estimate of the base position in the map frame: map->odom (held at its latest value, since it is
    published in steps) composed with odom->base_link (interpolated). Both are rows (t, x, y, yaw) in seconds.
    Sampled at `times` (default: the odom->base_link stamps). Returns (times, (N,2) xy). If map->odom was never
    published the odom path itself is returned, which is what a SLAM that stopped publishing would give."""
    ob = np.asarray(odom_base, float)
    if len(ob) < 2:
        raise ValueError('need at least 2 odom->base_link samples')
    ts = ob[:, 0] if times is None else np.asarray(times, float)
    bx, by, byaw = _interp_pose(ob, ts)
    if len(map_odom) == 0:
        return ts, np.column_stack([bx, by])
    mo = np.asarray(map_odom, float)
    idx = np.clip(np.searchsorted(mo[:, 0], ts, side='right') - 1, 0, len(mo) - 1)
    mx, my, myaw = mo[idx, 1], mo[idx, 2], mo[idx, 3]
    c, sn = np.cos(myaw), np.sin(myaw)
    return ts, np.column_stack([mx + c * bx - sn * by, my + sn * bx + c * by])


def match_truth(t_est, t_gt, gt_xy):
    """Truth position at each estimate time by linear interpolation; estimate times outside the truth span are dropped.
    Returns (keep mask, (M,2) truth)."""
    t_est, t_gt, g = np.asarray(t_est, float), np.asarray(t_gt, float), np.asarray(gt_xy, float)
    keep = (t_est >= t_gt[0]) & (t_est <= t_gt[-1])
    return keep, np.column_stack([np.interp(t_est[keep], t_gt, g[:, 0]), np.interp(t_est[keep], t_gt, g[:, 1])])


def overlay_plot(slam_pts, true_pts, path, title=''):
    """PNG: true walls grey, SLAM wall cells within 10 cm blue, 10-50 cm orange, over 50 cm red (ghost cells)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from scipy.spatial import cKDTree
    s, t = np.asarray(slam_pts, float), np.asarray(true_pts, float)
    d = cKDTree(t).query(s)[0]
    fig, ax = plt.subplots(figsize=(7, 7))
    ax.scatter(t[:, 0], t[:, 1], s=2, c='#bbbbbb', label='true walls')
    for lo, hi, col, lab in ((0, .1, '#1f77b4', 'within 10 cm'), (.1, .5, '#ff7f0e', '10-50 cm'), (.5, 1e9, '#d62728', 'ghost (>50 cm)')):
        m = (d >= lo) & (d < hi)
        ax.scatter(s[m, 0], s[m, 1], s=3, c=col, label=f'{lab} ({int(m.sum())})')
    ax.set_aspect('equal'); ax.legend(loc='upper right', markerscale=4, fontsize=8)
    ax.set_title(title or 'SLAM wall cells vs true walls'); ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    fig.tight_layout(); fig.savefig(path, dpi=110); plt.close(fig)
