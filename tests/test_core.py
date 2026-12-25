import numpy as np

from slam_score import grid_points, max_gap, path_length, truth_points, wall_metrics


def _wall():
    return np.stack([np.linspace(0, 5, 101), np.zeros(101)], 1)


def test_exact_walls_all_within_10cm():
    m = wall_metrics(_wall(), _wall())
    assert m['within10_pct'] == 100.0 and m['ghost_05'] == 0


def test_ghost_cells_counted():
    m = wall_metrics(np.vstack([_wall(), [[2.0, 0.7], [2.0, 1.5], [3.0, 0.2]]]), _wall())
    assert m['ghost_05'] == 2 and m['ghost_1'] == 1 and m['n'] == 104


def test_shifted_walls_fail_10cm():
    m = wall_metrics(_wall() + [0.0, 0.3], _wall())
    assert m['within10_pct'] == 0.0 and abs(m['median_cm'] - 30.0) < 1.0


def test_path_length_and_gap():
    assert abs(path_length([[0, 0], [3, 4], [3, 10]]) - 11.0) < 1e-9
    assert path_length([[0, 0]]) == 0.0
    assert max_gap([0.0, 0.5, 3.5, 4.0]) == 3.0


def test_grid_points_origin_and_cells():
    data = [0, 100, 0, 0]          # 2x2 grid, one occupied cell at x index 1, y index 0
    p = grid_points(data, 2, 2, 0.5, 1.0, 2.0)
    assert p.shape == (1, 2) and abs(p[0, 0] - 1.75) < 1e-9 and abs(p[0, 1] - 2.25) < 1e-9


def test_truth_points_from_pgm(tmp_path):
    img = np.full((4, 4), 254, np.uint8); img[3, 2] = 0     # top image row is y max; row 3 = bottom = y index 0
    (tmp_path / 't.pgm').write_bytes(b'P5\n4 4\n255\n' + img.tobytes())
    (tmp_path / 't.yaml').write_text('resolution: 0.1\norigin: [1.0, 2.0, 0.0]\n')
    p = truth_points(str(tmp_path / 't.pgm'), str(tmp_path / 't.yaml'))
    assert p.shape == (1, 2) and abs(p[0, 0] - 1.25) < 1e-9 and abs(p[0, 1] - 2.05) < 1e-9


def test_completeness_drops_when_walls_missing():
    half = _wall()[:50]
    m = wall_metrics(half, _wall())
    assert m['within10_pct'] == 100.0 and m['complete10_pct'] < 60
    assert wall_metrics(_wall(), _wall())['complete10_pct'] == 100.0


def test_icp_recovers_shift_and_free_space_counts():
    from slam_score.core import free_space_metrics, icp_align
    rng = np.random.default_rng(1)
    walls = np.vstack([np.stack([np.linspace(0, 6, 200), np.zeros(200)], 1), np.stack([np.zeros(200), np.linspace(0, 4, 200)], 1)])
    moved = walls + [0.3, -0.2]
    al, R, t, r0, r1 = icp_align(moved, walls)
    assert r1 < 0.2 * r0 and wall_metrics(al, walls)['within10_pct'] > 95
    gx, gy = np.meshgrid(np.arange(1, 6, 0.25), np.arange(1, 4, 0.25))
    free = np.stack([gx.ravel(), gy.ravel()], 1)
    clean = free_space_metrics(walls, free, walls, 0.05)
    dirty = free_space_metrics(np.vstack([walls, free[:10]]), free, walls, 0.05)
    assert clean['occupied_in_free'] == 0 and dirty['occupied_in_free'] > 0


def test_shared_report_follows_doctor_schema():
    from types import SimpleNamespace
    from slam_score.cli import shared_report
    a = SimpleNamespace(min_travel=10.0, wall_pct=70.0, max_ghost=5, max_gap=2.0)
    wm = wall_metrics(_wall(), _wall())
    assert not {'schema_version', 'tool', 'version', 'status', 'exit_code', 'findings'} & set(wm)
    ok = shared_report(wm, 12.0, 0.5, True, a)
    assert ok['schema_version'] == 1 and ok['tool'] == 'slam_score' and ok['status'] == 'ok' and ok['exit_code'] == 0
    assert ok['findings'][0]['code'] == 'SLAM_SCORE_PASS' and ok['findings'][0]['severity'] == 'info'
    bad = shared_report(dict(wm, within10_pct=40.0, ghost_05=9), 3.0, 3.0, False, a)
    assert bad['status'] == 'error' and bad['exit_code'] == 1
    assert {f['code'] for f in bad['findings']} == {'TRAVEL_TOO_SHORT', 'WALLS_OFF_TRUTH', 'GHOST_WALLS', 'MAP_ODOM_GAP'}
    assert all(set(f) == {'code', 'severity', 'message', 'evidence'} for f in bad['findings'])


def test_ate_rpe_align_removes_a_rigid_offset():
    from slam_score.core import ate_rpe
    t = np.linspace(0, 6, 120)
    gt = np.stack([t, np.sin(t)], 1)
    th = 0.3
    R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    est = gt @ R.T + [2.0, -1.0]
    assert ate_rpe(est, gt)['ate_rmse_m'] < 1e-6
    assert ate_rpe(est, gt, align=False)['ate_rmse_m'] > 1.0
    noisy = gt + np.random.default_rng(0).normal(0, 0.05, gt.shape)
    r = ate_rpe(noisy, gt)
    assert 0.03 < r['ate_rmse_m'] < 0.08 and r['rpe_rmse_m'] > 0


def _rows(t, x, y, yaw):
    return np.column_stack([t, x, y, yaw])


def test_estimated_path_composes_map_odom_with_odom_base():
    from slam_score.core import estimated_path
    t = np.arange(0, 10, 0.1)
    ob = _rows(t, 0.5 * t, 0 * t, 0 * t)                       # drives along odom x
    mo = _rows([0.0], [2.0], [1.0], [np.pi / 2])               # map->odom rotated 90 deg, shifted
    _, est = estimated_path(mo, ob)
    assert np.allclose(est[0], [2.0, 1.0]) and np.allclose(est[-1], [2.0, 1.0 + 0.5 * t[-1]])
    _, plain = estimated_path([], ob)
    assert np.allclose(plain[:, 0], 0.5 * t)


def test_trajectory_error_zero_when_map_odom_corrects_exactly_and_nonzero_when_stale():
    from slam_score.cli import trajectory_error
    t = np.arange(0, 20, 0.1)
    gt = np.column_stack([t, 0.3 * np.sin(t)])
    drift = 0.02 * t                                           # odometry drifts in x
    ob = _rows(t, t + drift, 0.3 * np.sin(t), 0 * t)
    # SLAM keeps map->odom correcting the drift exactly (stepwise every 0.1 s)
    mo = _rows(t, -drift, 0 * t, 0 * t)
    good = trajectory_error(mo, ob, t, gt, align=False)
    assert good['ate_rmse_m'] < 1e-9
    bad = trajectory_error([], ob, t, gt, align=False)         # map->odom never published: raw odometry drift remains
    assert bad['ate_rmse_m'] > 0.1
    assert trajectory_error([], ob[:1], t, gt) is None
    assert trajectory_error([], ob, t + 100, gt) is None       # no time overlap


def test_truth_points_accepts_pgm_header_comment(tmp_path):
    from slam_score.core import truth_free_points, truth_points
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# CREATOR: GIMP\n2 1\n255\n' + bytes([0, 254]))
    (tmp_path / 'm.yaml').write_text('resolution: 0.5\norigin: [1.0, 2.0, 0]\n')
    assert truth_points(tmp_path / 'm.pgm', tmp_path / 'm.yaml').tolist() == [[1.25, 2.25]]
    assert truth_free_points(tmp_path / 'm.pgm', tmp_path / 'm.yaml').tolist() == [[1.75, 2.25]]
