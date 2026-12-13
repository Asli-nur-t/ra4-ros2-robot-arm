import math
import os
import sys
import xml.dom.minidom

import numpy as np
import pytest

sys.path.insert(0, os.path.dirname(__file__))
import synthetic_drive as sd  # noqa: E402

from ra4_mapping import map_tools  # noqa: E402
from ra4_mapping.grid_mapping import (LogOddsGrid, MapperParams, PoseBuffer,  # noqa: E402
                                      bresenham, sensor_pose)
from ra4_mapping.layout import (layout_from_dict, load_layout, raycast,  # noqa: E402
                                ground_truth_grid, spec_around)
from ra4_mapping.map_eval import compare  # noqa: E402
from ra4_mapping.map_io import load_map, save_map, trinary  # noqa: E402
from ra4_mapping.world_gen import world_sdf  # noqa: E402

PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LAYOUT = os.path.join(PKG, 'worlds', 'apartment.layout.yaml')
ANGLES = -math.pi + np.arange(360) * 2 * math.pi / 360
INC = 2 * math.pi / 360


@pytest.fixture(scope='module')
def lay():
    return load_layout(LAYOUT)


# ------------------------------------------------------------ duzen
def test_layout_loads(lay):
    assert lay.bounds == (-6.0, -4.0, 6.0, 4.0)
    assert len(lay.walls) == 16 and len(lay.boxes) == 10 and len(lay.cylinders) == 2
    assert not lay.occupied(*lay.robot_start[:2])


@pytest.mark.parametrize('bad', [
    {'name': 'x', 'walls': [[0, 0, 1, 1]] * 4},                          # capraz duvar
    {'name': '1bad', 'walls': [[0, 0, 1, 0]] * 4},                       # gecersiz ad
    {'name': 'x', 'walls': [[0, 0, 1, 0]]},                              # az duvar
    {'name': 'x', 'walls': [[-1, 0, 1, 0]] * 4, 'robot_start': [0, 0, 0]},   # robot duvarda
    {'name': 'x', 'walls': [[0, 0, 1e6, 0]] * 4},                        # aralik disi
    {'name': 'x', 'walls': [[0, 0, 1, 0]] * 4, 'boxes': {'a;b': [0, 0, 1, 1, 0, 1]}},
])
def test_layout_rejects_bad_input(bad):
    with pytest.raises(ValueError):
        layout_from_dict(bad)


def test_ground_truth(lay):
    spec = spec_around(lay, 0.05)
    g = ground_truth_grid(lay, spec)
    cell = lambda x, y: g[int((y - spec.origin_y) / 0.05), int((x - spec.origin_x) / 0.05)]  # noqa: E731
    assert cell(-5.0, 0.0) == 0            # koridor bos
    assert cell(-6.0, 0.0) == 100          # dis duvar
    assert cell(-6.4, 0.0) == -1           # dairenin disi
    assert cell(4.0, 2.6) == 100           # kolon


def test_raycast_known_distances(lay):
    r = raycast(lay, -5.0, 0.0, np.array([math.pi, 0.0, math.pi / 2]), 8.0)
    assert r[0] == pytest.approx(0.925)    # bati duvari ic yuzu -5.925
    assert math.isinf(r[1])                # koridor 8 m'den uzun
    assert r[2] == pytest.approx(0.675)    # koridor kuzey duvari ic yuzu 0.675


def test_world_sdf_is_valid_xml(lay):
    doc = xml.dom.minidom.parseString(world_sdf(lay))
    names = {m.getAttribute('name') for m in doc.getElementsByTagName('model')}
    assert {'apartment_walls', 'sofa', 'column_a', 'ground_plane'} <= names


# ------------------------------------------------------------ cekirdek
def test_bresenham_connected_and_complete():
    rng = np.random.default_rng(0)
    for _ in range(200):
        x0, y0, x1, y1 = (int(v) for v in rng.integers(-30, 30, 4))
        cells = bresenham(x0, y0, x1, y1)
        assert cells[0] == (x0, y0) and cells[-1] == (x1, y1)
        assert len(cells) == max(abs(x1 - x0), abs(y1 - y0)) + 1
        for (a, b), (c, d) in zip(cells, cells[1:]):
            assert max(abs(c - a), abs(d - b)) == 1


def test_single_scan_marks_walls_and_free(lay):
    p = MapperParams()
    g = LogOddsGrid(p)
    sx, sy, syaw = sensor_pose(*lay.robot_start, *sd.LASER)
    g.update(sx, sy, syaw, raycast(lay, sx, sy, syaw + ANGLES, 8.0), -math.pi, INC, 0.12, 8.0)
    occ = g.occupancy()
    met, _ = compare(trinary(occ, 0.65, 0.4), p.resolution, (p.origin_x, p.origin_y), lay)
    assert met['dolu_kesinlik'] > 0.99    # tek taramada isaretlenen engeller gercek
    cx, cy = g.to_cell(-5.5, 0.0)
    assert g.L[cy, cx] == pytest.approx(p.l_free)          # robotla bati duvari arasi


def test_out_of_range_only_frees():
    p = MapperParams(range_limit=2.0)
    g = LogOddsGrid(p)
    g.update(0.0, 0.0, 0.0, np.full(360, np.inf), -math.pi, INC, 0.12, 8.0)
    assert (g.L > 0).sum() == 0 and g.observed.sum() > 0
    ys, xs = np.nonzero(g.observed)
    d = np.hypot(p.origin_x + (xs + 0.5) * p.resolution, p.origin_y + (ys + 0.5) * p.resolution)
    assert d.max() <= 2.0 + p.resolution
    g2 = LogOddsGrid(MapperParams(max_range_free=False))
    g2.update(0.0, 0.0, 0.0, np.full(360, np.inf), -math.pi, INC, 0.12, 8.0)
    assert g2.observed.sum() == 0


def test_invalid_readings_ignored():
    g = LogOddsGrid(MapperParams())
    g.update(0.0, 0.0, 0.0, np.r_[np.full(180, np.nan), np.full(180, 0.05)], -math.pi, INC,
             0.12, 8.0)
    assert g.observed.sum() == 0


def test_clamping_and_outside_sensor():
    p = MapperParams()
    g = LogOddsGrid(p)
    for _ in range(50):
        g.update(0.0, 0.0, 0.0, np.full(360, 1.0), -math.pi, INC, 0.12, 8.0)
    assert g.L.max() == pytest.approx(p.l_max) and g.L.min() == pytest.approx(p.l_min)
    assert g.update(100.0, 0.0, 0.0, np.full(360, 1.0), -math.pi, INC, 0.12, 8.0) is False


@pytest.mark.parametrize('bad', [{'nope': 1}, {'l_occ': -1.0}, {'resolution': 0.0001},
                                 {'max_range_free': 'yes'}, {'size_x': 1000.0},
                                 {'occ_threshold': 0.4}])
def test_params_validation(bad):
    with pytest.raises(ValueError):
        MapperParams.from_dict(bad)


def test_pose_buffer_interpolates_and_wraps():
    b = PoseBuffer()
    b.add(1.0, 0.0, 0.0, math.pi - 0.1)
    b.add(1.1, 1.0, 2.0, -math.pi + 0.1)
    x, y, a = b.at(1.05, 0.1)
    assert (x, y) == pytest.approx((0.5, 1.0))
    assert abs(math.atan2(math.sin(a), math.cos(a))) == pytest.approx(math.pi, abs=1e-9)
    assert b.at(5.0, 0.1) is None and b.at(0.5, 0.1) is None


def test_map_io_roundtrip(tmp_path):
    grid = np.full((20, 30), -1, dtype=np.int8)
    grid[2:5, 3:9] = 100
    grid[10:15, :] = 0
    grid[16, 4] = 50                                 # belirsiz -> bilinmiyor
    save_map(str(tmp_path / 'm'), grid, 0.05, (-1.0, 2.0))
    back, res, origin = load_map(str(tmp_path / 'm.yaml'))
    assert res == 0.05 and origin == (-1.0, 2.0)
    assert np.array_equal(back, trinary(grid))


# ------------------------------------------------------------ butun surus
def test_synthetic_path_is_collision_free(lay):
    assert sd.path_clear(lay) is None


def test_full_drive_map_quality(lay):
    scans, poses = sd.drive(lay)
    p = MapperParams()
    g = map_tools.replay(scans[::2], poses, p, sd.LASER)
    met, _ = compare(trinary(g.occupancy()), p.resolution, (p.origin_x, p.origin_y), lay)
    assert met['kapsama'] > 0.97
    assert met['dolu_kesinlik'] > 0.98 and met['F1'] > 0.9
    assert met['ort_hata_cm'] < 3.0


def test_variants_file():
    v = map_tools.load_variants(os.path.join(PKG, 'config', 'variants.yaml'))
    assert 'A_varsayilan' in v and v['B_kaba_cozunurluk'].resolution == pytest.approx(0.10)
    assert v['A_varsayilan'].l_free == pytest.approx(-0.25)
