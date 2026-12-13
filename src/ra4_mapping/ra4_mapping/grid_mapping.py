"""Bilinen pozla 2D doluluk izgarasi haritalama (log-odds), ROS'tan bagimsiz cekirdek.

Yontem (Thrun, Burgard, Fox - Probabilistic Robotics, Bolum 9, "occupancy grid mapping"):
  Her hucre i icin l_i = log(p_i / (1 - p_i)) tutulur; baslangicta l_i = 0 (p = 0.5, bilinmiyor).
  Her lazer isini icin robotun bilinen pozundan isinin bittigi noktaya Bresenham dogrusu cizilir:
    - isinin gectigi hucreler (son hucre haric):  l_i += l_free   (< 0, bos olma kaniti)
    - isinin bittigi hucre (engel yuzeyi):        l_i += l_occ    (> 0, dolu olma kaniti)
    - menzil disi isin (carpmadi): range_limit'e kadar bos kaniti, dolu hucre yok
      (max_range_free kapaliysa hic kullanilmaz)
  l_i [l_min, l_max] araliginda kirpilir: tek bir hatali olcum haritayi kalici bozmasin, harita
  degisen ortama uyum saglayabilsin. Bir taramada bir hucre en fazla bir kez guncellenir; ayni
  taramada hem bos hem dolu gorulen hucre dolu sayilir (isin uclari yakin isinlarla cakisir).
  Olasilik: p_i = 1 - 1 / (1 + exp(l_i)).

l_free neden l_occ'tan kucuk? Engel yuzeyi cogu zaman bir hucreyi ortadan boler; yuzeye yatik
gelen isinlar bu hucrenin bos yarisindan gecip onu "bos" diye isaretler. Bos kaniti dolu kaniti
kadar guclu olursa (or. -0.40), duvar boyunca giden robotun gordugu yuzey hucreleri zamanla bosa
doner ve duvar haritada incelir/kopar. -0.25 ile bir hucre, gorulmelerinin yaklasik %25'inde
isin ucu olmussa dolu kalir (gmapping'in "hit/visit > 0.25" kuralina benzer).

Hucre durumu: hic guncellenmemis -> bilinmiyor (-1); aksi halde p*100 (0..100).
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, fields

import numpy as np
import yaml


@dataclass(frozen=True)
class MapperParams:
    resolution: float = 0.05        # m/hucre
    origin_x: float = -7.0          # haritanin sol alt kosesi (m, map cercevesi)
    origin_y: float = -5.0
    size_x: float = 14.0            # m
    size_y: float = 10.0
    l_occ: float = 0.85             # log-odds artisi, dolu (p_hit ~ 0.70)
    l_free: float = -0.25           # log-odds artisi, bos (p ~ 0.44)
    l_min: float = -4.0             # kirpma (p ~ 0.018)
    l_max: float = 4.0              # kirpma (p ~ 0.982)
    range_limit: float = 8.0        # bundan uzun isinlar "menzil disi" sayilir
    max_range_free: bool = True     # menzil disi isinlar bos alan kaniti versin mi
    beam_step: int = 1              # her n. isini kullan (1 = hepsi)
    occ_threshold: float = 0.65     # istatistik/kayit: p >= -> dolu
    free_threshold: float = 0.25    # p <= -> bos

    def validate(self) -> 'MapperParams':
        if not 0.005 <= self.resolution <= 1.0:
            raise ValueError('resolution 0.005..1.0 m olmali')
        if not (0.5 <= self.size_x <= 200 and 0.5 <= self.size_y <= 200):
            raise ValueError('size_x/size_y 0.5..200 m olmali')
        if (self.size_x / self.resolution) * (self.size_y / self.resolution) > 16e6:
            raise ValueError('harita cok buyuk (en fazla 16 milyon hucre)')
        if not (self.l_occ > 0 and self.l_free < 0 and self.l_min < 0 < self.l_max):
            raise ValueError('l_occ > 0, l_free < 0, l_min < 0 < l_max olmali')
        if not 0.1 <= self.range_limit <= 100:
            raise ValueError('range_limit 0.1..100 m olmali')
        if not 1 <= int(self.beam_step) <= 100:
            raise ValueError('beam_step 1..100 olmali')
        if not 0.0 < self.free_threshold < 0.5 < self.occ_threshold < 1.0:
            raise ValueError('0 < free_threshold < 0.5 < occ_threshold < 1 olmali')
        return self

    @staticmethod
    def from_dict(d: dict) -> 'MapperParams':
        known = {f.name: f.type for f in fields(MapperParams)}
        unknown = set(d) - set(known)
        if unknown:
            raise ValueError(f'bilinmeyen parametre(ler): {sorted(unknown)}')
        conv = {}
        for k, v in d.items():
            base = MapperParams.__dataclass_fields__[k].default
            if isinstance(base, bool):
                if not isinstance(v, bool):
                    raise ValueError(f'{k}: true/false olmali')
                conv[k] = v
            elif isinstance(base, int):
                conv[k] = int(v)
            else:
                conv[k] = float(v)
        return MapperParams(**conv).validate()


def prob_to_logodds(p: float) -> float:
    return math.log(p / (1.0 - p))


def bresenham(x0: int, y0: int, x1: int, y1: int):
    """(x0, y0)'dan (x1, y1)'e Bresenham dogrusu: gecilen hucreler, iki uc dahil."""
    dx, dy = abs(x1 - x0), -abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx + dy
    cells = []
    while True:
        cells.append((x0, y0))
        if x0 == x1 and y0 == y1:
            return cells
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


class LogOddsGrid:
    def __init__(self, params: MapperParams):
        self.p = params.validate()
        self.nx = int(math.ceil(params.size_x / params.resolution))
        self.ny = int(math.ceil(params.size_y / params.resolution))
        self.L = np.zeros((self.ny, self.nx), dtype=np.float32)
        self.observed = np.zeros((self.ny, self.nx), dtype=bool)
        self.scans = 0
        self.skipped = 0

    # -------------------------------------------------------- koordinatlar
    def to_cell(self, x: float, y: float):
        return (int(math.floor((x - self.p.origin_x) / self.p.resolution)),
                int(math.floor((y - self.p.origin_y) / self.p.resolution)))

    def in_grid(self, cx: int, cy: int) -> bool:
        return 0 <= cx < self.nx and 0 <= cy < self.ny

    # -------------------------------------------------------- guncelleme
    def update(self, sensor_x: float, sensor_y: float, sensor_yaw: float, ranges,
               angle_min: float, angle_increment: float, range_min: float,
               range_max: float) -> bool:
        """Tek tarama ile haritayi gunceller. Sensor harita disindaysa False."""
        p = self.p
        c0 = self.to_cell(sensor_x, sensor_y)
        if not self.in_grid(*c0):
            self.skipped += 1
            return False
        ranges = np.asarray(ranges, dtype=float)
        idx = np.arange(0, ranges.size, int(p.beam_step))
        r = ranges[idx]
        ang = sensor_yaw + angle_min + idx * angle_increment
        limit = min(p.range_limit, range_max)
        finite = np.isfinite(r)
        # engele carpan isin; cok yakin (< range_min) ve NaN olcumler gecersiz, atlanir
        hit = finite & (r >= range_min) & (r < limit - 1e-3)
        # carpmayan isin: +inf ya da menzil sinirinda/otesinde
        maxr = (np.isposinf(r) | (finite & (r >= limit - 1e-3)))
        if not p.max_range_free:
            maxr[:] = False
        free_cells, occ_cells = set(), set()
        nx, ny = self.nx, self.ny
        for i in np.nonzero(hit | maxr)[0]:
            dist = r[i] if hit[i] else limit
            ex = sensor_x + dist * math.cos(ang[i])
            ey = sensor_y + dist * math.sin(ang[i])
            c1 = self.to_cell(ex, ey)
            ray = bresenham(c0[0], c0[1], c1[0], c1[1])
            last = len(ray) - 1
            for k, (cx, cy) in enumerate(ray):
                if not (0 <= cx < nx and 0 <= cy < ny):
                    break
                if k == last and hit[i]:
                    occ_cells.add(cy * nx + cx)
                else:
                    free_cells.add(cy * nx + cx)
        free_cells -= occ_cells
        flat_L, flat_obs = self.L.reshape(-1), self.observed.reshape(-1)
        if free_cells:
            f = np.fromiter(free_cells, dtype=np.int64, count=len(free_cells))
            flat_L[f] += p.l_free
            flat_obs[f] = True
        if occ_cells:
            o = np.fromiter(occ_cells, dtype=np.int64, count=len(occ_cells))
            flat_L[o] += p.l_occ
            flat_obs[o] = True
        np.clip(self.L, p.l_min, p.l_max, out=self.L)
        self.scans += 1
        return True

    # -------------------------------------------------------- cikti
    def probability(self) -> np.ndarray:
        return 1.0 - 1.0 / (1.0 + np.exp(self.L.astype(float)))

    def occupancy(self) -> np.ndarray:
        """ROS OccupancyGrid degerleri: -1 bilinmiyor, 0..100 (satir = y)."""
        out = np.full(self.L.shape, -1, dtype=np.int8)
        out[self.observed] = np.rint(self.probability()[self.observed] * 100.0).astype(np.int8)
        return out

    def stats(self) -> dict:
        prob = self.probability()
        occ = self.observed & (prob >= self.p.occ_threshold)
        free = self.observed & (prob <= self.p.free_threshold)
        return {'scans': self.scans, 'skipped': self.skipped,
                'known_cells': int(self.observed.sum()), 'occupied_cells': int(occ.sum()),
                'free_cells': int(free.sum()),
                'known_area_m2': round(float(self.observed.sum()) * self.p.resolution ** 2, 2)}


def sensor_pose(robot_x: float, robot_y: float, robot_yaw: float, laser_x: float,
                laser_y: float, laser_yaw: float):
    """Robotun (base_link) pozundan lazerin harita pozunu hesaplar."""
    c, s = math.cos(robot_yaw), math.sin(robot_yaw)
    return (robot_x + laser_x * c - laser_y * s, robot_y + laser_x * s + laser_y * c,
            robot_yaw + laser_yaw)


def yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_to_sec(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


def load_laser_offset(path: str):
    with open(path, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    lz = cfg['laser']
    return float(lz['x']), float(lz['y']), float(lz['yaw'])


class PoseBuffer:
    """Zaman sirali (t, x, y, yaw) tamponu ve ara degerleme."""

    def __init__(self, maxlen=500):
        self.buf = deque(maxlen=maxlen)

    def add(self, t, x, y, yaw):
        if self.buf and t < self.buf[-1][0]:
            self.buf.clear()                 # zaman geri gitti (simulasyon sifirlandi)
        self.buf.append((t, x, y, yaw))

    def at(self, t: float, tolerance: float):
        if not self.buf:
            return None
        prev = None
        for item in self.buf:
            if item[0] >= t:
                if prev is None:
                    return item[1:] if item[0] - t <= tolerance else None
                t0, x0, y0, a0 = prev
                t1, x1, y1, a1 = item
                if t1 - t0 > 2 * tolerance:
                    break
                w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
                da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
                return x0 + w * (x1 - x0), y0 + w * (y1 - y0), a0 + w * da
            prev = item
        last = self.buf[-1]
        return last[1:] if 0.0 <= t - last[0] <= tolerance else None
