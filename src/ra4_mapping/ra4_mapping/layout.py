"""Daire duzeni: duvarlar, mobilyalar ve bunlardan turetilen her sey.

Tek kaynak `worlds/apartment.layout.yaml`. Buradan:
  - Gazebo dunyasi (world_gen.py),
  - gercek (ground-truth) doluluk haritasi (ground_truth_grid),
  - testlerde ve sahte simulasyonda kullanilan gurultusuz lazer (raycast)
uretilir. Boylece Gazebo'daki duvarla karsilastirdigimiz harita birebir ayni geometridir.
"""
from __future__ import annotations

import math
import os
import re
from dataclasses import dataclass, field

import numpy as np
import yaml

MAX_LAYOUT_BYTES = 256 * 1024
MAX_SHAPES = 500
NAME_RE = re.compile(r'^[A-Za-z][A-Za-z0-9_]{0,40}$')
COORD_LIMIT = 100.0


@dataclass(frozen=True)
class Rect:
    """Yonlu dikdortgen (duvar ya da kutu), yerde duran prizma."""
    name: str
    cx: float
    cy: float
    lx: float
    ly: float
    yaw: float          # radyan
    height: float

    def contains(self, px, py):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = np.asarray(px) - self.cx, np.asarray(py) - self.cy
        u = dx * c + dy * s
        v = -dx * s + dy * c
        return (np.abs(u) <= self.lx / 2) & (np.abs(v) <= self.ly / 2)

    def corners(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        pts = []
        for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
            u, v = su * self.lx / 2, sv * self.ly / 2
            pts.append((self.cx + u * c - v * s, self.cy + u * s + v * c))
        return pts


@dataclass(frozen=True)
class Circle:
    name: str
    cx: float
    cy: float
    r: float
    height: float

    def contains(self, px, py):
        return (np.asarray(px) - self.cx) ** 2 + (np.asarray(py) - self.cy) ** 2 <= self.r ** 2


@dataclass
class Layout:
    name: str
    wall_thickness: float
    wall_height: float
    robot_start: tuple
    walls: list = field(default_factory=list)       # Rect
    boxes: list = field(default_factory=list)       # Rect
    cylinders: list = field(default_factory=list)   # Circle
    wall_segments: list = field(default_factory=list)  # (x1, y1, x2, y2)

    @property
    def shapes(self):
        return [*self.walls, *self.boxes, *self.cylinders]

    @property
    def bounds(self):
        """Duvar orta cizgilerinin kapsadigi alan (xmin, ymin, xmax, ymax): dairenin ici."""
        xs = [v for seg in self.wall_segments for v in (seg[0], seg[2])]
        ys = [v for seg in self.wall_segments for v in (seg[1], seg[3])]
        return min(xs), min(ys), max(xs), max(ys)

    def occupied(self, px, py):
        px, py = np.asarray(px, dtype=float), np.asarray(py, dtype=float)
        out = np.zeros(np.broadcast(px, py).shape, dtype=bool)
        for s in self.shapes:
            out |= s.contains(px, py)
        return out

    def inside(self, px, py):
        """Dairenin ic alani (dis duvarlarin orta cizgisi icinde)."""
        x0, y0, x1, y1 = self.bounds
        px, py = np.asarray(px), np.asarray(py)
        return (px >= x0) & (px <= x1) & (py >= y0) & (py <= y1)


def _num(v, name, lo=-COORD_LIMIT, hi=COORD_LIMIT):
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
        raise ValueError(f'{name}: sayi olmali')
    if not lo <= v <= hi:
        raise ValueError(f'{name}={v} aralik disi [{lo}, {hi}]')
    return float(v)


def _list(v, n, name):
    if not isinstance(v, (list, tuple)) or len(v) != n:
        raise ValueError(f'{name}: {n} elemanli liste olmali')
    return v


def layout_from_dict(d: dict) -> Layout:
    if not isinstance(d, dict):
        raise ValueError('duzen dosyasi bir sozluk olmali')
    name = str(d.get('name', ''))
    if not NAME_RE.match(name):
        raise ValueError('name: harfle baslayan, harf/rakam/_ (en fazla 41)')
    t = _num(d.get('wall_thickness', 0.15), 'wall_thickness', 0.02, 1.0)
    h = _num(d.get('wall_height', 1.0), 'wall_height', 0.2, 5.0)
    start = _list(d.get('robot_start', [0, 0, 0]), 3, 'robot_start')
    lay = Layout(name, t, h, (_num(start[0], 'robot_start.x'), _num(start[1], 'robot_start.y'),
                              math.radians(_num(start[2], 'robot_start.yaw', -360, 360))))
    walls = d.get('walls') or []
    boxes = d.get('boxes') or {}
    cyls = d.get('cylinders') or {}
    if not isinstance(walls, list) or not isinstance(boxes, dict) or not isinstance(cyls, dict):
        raise ValueError('walls liste, boxes/cylinders sozluk olmali')
    if len(walls) + len(boxes) + len(cyls) > MAX_SHAPES:
        raise ValueError('cok fazla sekil')
    for i, w in enumerate(walls):
        x1, y1, x2, y2 = (_num(v, f'walls[{i}]') for v in _list(w, 4, f'walls[{i}]'))
        length = math.hypot(x2 - x1, y2 - y1)
        if length < 1e-6:
            raise ValueError(f'walls[{i}]: sifir uzunluk')
        if abs(x2 - x1) > 1e-9 and abs(y2 - y1) > 1e-9:
            raise ValueError(f'walls[{i}]: yalnizca yatay ya da dikey duvar desteklenir')
        lay.wall_segments.append((x1, y1, x2, y2))
        # Uclari kalinligin yarisi kadar uzat: koselerde bosluk kalmasin
        lay.walls.append(Rect(f'wall_{i}', (x1 + x2) / 2, (y1 + y2) / 2, length + t, t,
                              math.atan2(y2 - y1, x2 - x1), h))
    for name_, b in boxes.items():
        if not NAME_RE.match(str(name_)):
            raise ValueError(f'gecersiz kutu adi: {name_!r}')
        cx, cy, lx, ly, yaw, bh = _list(b, 6, f'boxes.{name_}')
        lay.boxes.append(Rect(str(name_), _num(cx, 'cx'), _num(cy, 'cy'),
                              _num(lx, 'lx', 0.02, 20), _num(ly, 'ly', 0.02, 20),
                              math.radians(_num(yaw, 'yaw', -360, 360)), _num(bh, 'h', 0.05, 5)))
    for name_, c in cyls.items():
        if not NAME_RE.match(str(name_)):
            raise ValueError(f'gecersiz silindir adi: {name_!r}')
        cx, cy, r, ch = _list(c, 4, f'cylinders.{name_}')
        lay.cylinders.append(Circle(str(name_), _num(cx, 'cx'), _num(cy, 'cy'),
                                    _num(r, 'r', 0.01, 5), _num(ch, 'h', 0.05, 5)))
    if len(lay.walls) < 4:
        raise ValueError('en az 4 duvar gerekli')
    if lay.occupied(lay.robot_start[0], lay.robot_start[1]):
        raise ValueError('robot_start bir engelin icinde')
    return lay


def load_layout(path: str) -> Layout:
    if os.path.getsize(path) > MAX_LAYOUT_BYTES:
        raise ValueError('duzen dosyasi cok buyuk')
    with open(path, 'r', encoding='utf-8') as f:
        return layout_from_dict(yaml.safe_load(f))


# ---------------------------------------------------------------- gercek harita
@dataclass(frozen=True)
class GridSpec:
    resolution: float
    origin_x: float
    origin_y: float
    width: int          # hucre (x)
    height: int         # hucre (y)

    def cell_centers(self):
        xs = self.origin_x + (np.arange(self.width) + 0.5) * self.resolution
        ys = self.origin_y + (np.arange(self.height) + 0.5) * self.resolution
        return np.meshgrid(xs, ys)          # (height, width)


def spec_around(layout: Layout, resolution: float, margin: float = 0.5) -> GridSpec:
    x0, y0, x1, y1 = layout.bounds
    x0, y0, x1, y1 = x0 - margin, y0 - margin, x1 + margin, y1 + margin
    w = int(math.ceil((x1 - x0) / resolution))
    h = int(math.ceil((y1 - y0) / resolution))
    return GridSpec(resolution, x0, y0, w, h)


def ground_truth_grid(layout: Layout, spec: GridSpec, supersample: int = 3) -> np.ndarray:
    """Gercek doluluk: 100 dolu, 0 bos, -1 bilinmiyor (dairenin disi). Satir = y.

    Bir hucre, icindeki supersample x supersample noktadan biri bile engelin icindeyse dolu
    sayilir: lazer engel yuzeyine degen hucreyi isaretledigi icin yuzey hucreleri dolu olmali."""
    res = spec.resolution
    occ = np.zeros((spec.height, spec.width), dtype=bool)
    offs = (np.arange(supersample) + 0.5) / supersample * res
    base_x = spec.origin_x + np.arange(spec.width) * res
    base_y = spec.origin_y + np.arange(spec.height) * res
    for ox in offs:
        for oy in offs:
            gx, gy = np.meshgrid(base_x + ox, base_y + oy)
            occ |= layout.occupied(gx, gy)
    cx, cy = spec.cell_centers()
    grid = np.full((spec.height, spec.width), -1, dtype=np.int8)
    grid[layout.inside(cx, cy)] = 0
    grid[occ] = 100
    return grid


# ---------------------------------------------------------------- gurultusuz lazer
def _segments(layout: Layout):
    segs = []
    for r in [*layout.walls, *layout.boxes]:
        c = r.corners()
        for i in range(4):
            segs.append((*c[i], *c[(i + 1) % 4]))
    return np.array(segs, dtype=float)


def raycast(layout: Layout, x: float, y: float, angles, max_range: float,
            segments=None) -> np.ndarray:
    """(x, y)'den verilen dunya acilarinda isin mesafeleri; carpmazsa inf."""
    angles = np.asarray(angles, dtype=float)
    dx, dy = np.cos(angles)[:, None], np.sin(angles)[:, None]
    seg = _segments(layout) if segments is None else segments
    ax, ay, bx, by = seg[:, 0], seg[:, 1], seg[:, 2], seg[:, 3]
    ex, ey = bx - ax, by - ay
    denom = dx * ey - dy * ex                      # (N, M)
    with np.errstate(divide='ignore', invalid='ignore'):
        t = ((ax - x) * ey - (ay - y) * ex) / denom     # isin parametresi
        u = ((ax - x) * dy - (ay - y) * dx) / denom     # parca parametresi
    hit = (np.abs(denom) > 1e-12) & (t > 1e-9) & (u >= 0) & (u <= 1)
    best = np.where(hit, t, np.inf).min(axis=1)
    for c in layout.cylinders:
        fx, fy = x - c.cx, y - c.cy
        b = fx * dx[:, 0] + fy * dy[:, 0]
        disc = b * b - (fx * fx + fy * fy - c.r * c.r)
        ok = disc >= 0
        tc = np.where(ok, -b - np.sqrt(np.where(ok, disc, 0)), np.inf)
        tc = np.where(tc > 1e-9, tc, np.inf)
        best = np.minimum(best, tc)
    best[best > max_range] = np.inf
    return best
