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
