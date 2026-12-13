"""Harita dosyalari: map_server bicimi (PGM + YAML), nav2 map_saver ile uyumlu.

Izgara degerleri ROS OccupancyGrid gibidir: -1 bilinmiyor, 0..100 doluluk olasiligi (%).
Kaydederken 'trinary' kipte: >= occupied_thresh*100 -> dolu (siyah, 0),
<= free_thresh*100 -> bos (beyaz, 254), arasi ve -1 -> bilinmiyor (gri, 205).
Goruntunun ust satiri haritanin en buyuk y'sidir. YAML'deki free_thresh piksel tonunu cozmek
icindir; ROS map_saver gelenegindeki gibi 0.196 yazilir ki gri (205) bos sanilmasin.
"""
from __future__ import annotations

import os

import numpy as np
import yaml

PGM_OCC, PGM_FREE, PGM_UNKNOWN = 0, 254, 205
MAX_CELLS = 4000 * 4000
MAX_YAML_BYTES = 64 * 1024


def trinary(grid: np.ndarray, occupied_thresh=0.65, free_thresh=0.25) -> np.ndarray:
    """-1/0..100 izgarayi -1/0/100 izgaraya indirger."""
    out = np.full(grid.shape, -1, dtype=np.int8)
    known = grid >= 0
    out[known & (grid >= occupied_thresh * 100.0)] = 100
    out[known & (grid <= free_thresh * 100.0)] = 0
    return out


def save_map(base_path: str, grid: np.ndarray, resolution: float, origin_xy,
             occupied_thresh=0.65, free_thresh=0.25) -> tuple:
    """<base>.pgm ve <base>.yaml yazar; yollarini dondurur."""
    if grid.ndim != 2 or grid.size > MAX_CELLS:
        raise ValueError('gecersiz izgara boyutu')
    if not 0.0 <= free_thresh < occupied_thresh <= 1.0:
        raise ValueError('esikler: 0 <= free < occupied <= 1')
    tri = trinary(grid, occupied_thresh, free_thresh)
    img = np.full(grid.shape, PGM_UNKNOWN, dtype=np.uint8)
    img[tri == 100] = PGM_OCC
    img[tri == 0] = PGM_FREE
    img = np.flipud(img)
    d = os.path.dirname(os.path.abspath(base_path))
    os.makedirs(d, exist_ok=True)
    pgm, yml = base_path + '.pgm', base_path + '.yaml'
    with open(pgm, 'wb') as f:
        f.write(f'P5\n# RA4 occupancy grid\n{img.shape[1]} {img.shape[0]}\n255\n'.encode())
        f.write(img.tobytes())
    meta = {'image': os.path.basename(pgm), 'mode': 'trinary', 'resolution': float(resolution),
            'origin': [float(origin_xy[0]), float(origin_xy[1]), 0.0], 'negate': 0,
            'occupied_thresh': 0.65, 'free_thresh': 0.196}
    with open(yml, 'w', encoding='utf-8') as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    return pgm, yml


def _read_pgm(path: str) -> np.ndarray:
    with open(path, 'rb') as f:
        data = f.read(MAX_CELLS + 1024)
    tokens, pos = [], 0
    while len(tokens) < 4:                      # P5 genislik yukseklik maxval
        while pos < len(data) and data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        tokens.append(data[start:pos])
    pos += 1
    if tokens[0] != b'P5':
        raise ValueError('yalnizca ikili PGM (P5) desteklenir')
    w, h, maxval = int(tokens[1]), int(tokens[2]), int(tokens[3])
    if not (0 < w * h <= MAX_CELLS and 0 < maxval < 256):
        raise ValueError('gecersiz PGM boyutu')
    px = np.frombuffer(data[pos:pos + w * h], dtype=np.uint8)
    if px.size != w * h:
        raise ValueError('PGM verisi eksik')
    return px.reshape(h, w)


def load_map(yaml_path: str):
    """map_server YAML'ini okur: (izgara -1/0/100, cozunurluk, (origin_x, origin_y))."""
    if os.path.getsize(yaml_path) > MAX_YAML_BYTES:
        raise ValueError('harita YAML dosyasi cok buyuk')
    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f)
    if not isinstance(meta, dict):
        raise ValueError('gecersiz harita YAML')
    image = str(meta.get('image', ''))
    if not image.endswith('.pgm'):
        raise ValueError('image bir .pgm dosyasi olmali')
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
    res = float(meta['resolution'])
    if not 0.001 <= res <= 10.0:
        raise ValueError('gecersiz cozunurluk')
    origin = meta.get('origin', [0, 0, 0])
    occ_t, free_t = float(meta.get('occupied_thresh', 0.65)), float(meta.get('free_thresh', 0.25))
    negate = int(meta.get('negate', 0))
    img = _read_pgm(image).astype(float)
    p = img / 255.0 if negate else (255.0 - img) / 255.0       # doluluk olasiligi
    grid = np.full(img.shape, -1, dtype=np.int8)
    grid[p > occ_t] = 100
    grid[p < free_t] = 0
    grid[img == PGM_UNKNOWN] = -1          # trinary gri her zaman bilinmiyor
    return np.flipud(grid).copy(), res, (float(origin[0]), float(origin[1]))
