import numpy as np
import pytest

from slam_score import core


def test_overlay_plot_writes_png(tmp_path):
    pytest.importorskip('matplotlib')
    t = np.stack([np.linspace(0, 5, 101), np.zeros(101)], 1)
    s = np.vstack([t, [[2.0, 0.8]]])
    out = tmp_path / 'o.png'
    core.overlay_plot(s, t, str(out))
    assert out.stat().st_size > 1000
