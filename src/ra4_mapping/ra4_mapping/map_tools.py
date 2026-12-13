"""Komut satiri araclari: haritayi kaydet, gercekle karsilastir, kayittan yeniden haritala.

  ros2 run ra4_mapping save_map -f ~/ra4_results/mapping/harita_A
      /map konusundaki son haritayi PGM+YAML olarak kaydeder (nav2 map_saver_cli ile ayni bicim).
  ros2 run ra4_mapping map_compare ~/ra4_results/mapping/harita_A.yaml
      gercek haritayla karsilastirir: olcutler + fark goruntusu (PNG) + CSV satiri.
  ros2 run ra4_mapping map_from_bag ~/ra4_results/mapping/surus1
      kaydedilen surusu (ros2 bag) config/variants.yaml'daki her parametre takimiyla yeniden
      haritalar ve karsilastirir: ayni veri, farkli parametre -> adil karsilastirma.
"""
from __future__ import annotations

import argparse
import csv
import os
import time

import numpy as np
import yaml

from ra4_mapping.grid_mapping import LogOddsGrid, MapperParams, sensor_pose
from ra4_mapping.layout import load_layout
from ra4_mapping.map_eval import DIFF_LEGEND, compare, diff_image
from ra4_mapping.map_io import load_map, save_map, trinary

RESULTS_DIR = os.path.expanduser('~/ra4_results/mapping')
MAX_VARIANTS = 10


def _share(*parts):
    try:
        from ament_index_python.packages import get_package_share_directory
        base = get_package_share_directory('ra4_mapping')
    except Exception:                                   # kaynak agacindan calistirma
        base = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    return os.path.join(base, *parts)


def _safe_name(name: str) -> str:
    keep = ''.join(c for c in name if c.isalnum() or c in '_-')
    if not keep:
        raise ValueError(f'gecersiz ad: {name!r}')
    return keep[:40]


# ------------------------------------------------------------------ save_map
def save_main(args=None):
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node

    from ra4_mapping.occupancy_mapper import MAP_QOS

    ap = argparse.ArgumentParser(description='/map konusundaki haritayi PGM+YAML kaydet')
    ap.add_argument('-f', '--file', default=os.path.join(RESULTS_DIR, 'map'),
                    help='uzantisiz dosya yolu')
    ap.add_argument('--timeout', type=float, default=10.0)
    a, ros_args = ap.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = Node('ra4_map_saver')
    got = []
    node.create_subscription(OccupancyGrid, '/map', got.append, MAP_QOS)
    t_end = time.monotonic() + max(1.0, min(a.timeout, 120.0))
    try:
        while not got and time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not got:
        raise SystemExit('/map alinamadi: haritalama dugumu calisiyor mu?')
    m = got[-1]
    grid = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
    pgm, yml = save_map(os.path.expanduser(a.file), grid, m.info.resolution,
                        (m.info.origin.position.x, m.info.origin.position.y))
    print(f'kaydedildi: {yml} ({m.info.width}x{m.info.height}, {m.info.resolution} m)')


# ------------------------------------------------------------------ map_compare
def _save_figure(img, res, origin, title, metrics, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    h, w = img.shape[:2]
    fig, ax = plt.subplots(figsize=(9, 6.6))
    ax.imshow(img, origin='lower', interpolation='nearest',
              extent=[origin[0], origin[0] + w * res, origin[1], origin[1] + h * res])
    ax.set_title(f'{title}\nF1={metrics["F1"]:.3f}  kapsama={metrics["kapsama"]:.1%}  '
                 f'ort. hata={metrics["ort_hata_cm"]:.1f} cm', fontsize=10)
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.legend(handles=[Patch(color=c, label=lab) for c, lab in DIFF_LEGEND],
              loc='upper center', bbox_to_anchor=(0.5, -0.1), ncol=3, fontsize=8)
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def _append_csv(path, row: dict):
    new = not os.path.exists(path)
    with open(path, 'a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)


def _fmt(metrics: dict) -> str:
    keys = ['kapsama', 'bos_dogrulugu', 'dolu_kesinlik', 'dolu_duyarlilik', 'F1',
            'hucre_dogrulugu', 'ort_hata_cm', 'maks_hata_cm']
    return '  '.join(f'{k}={metrics[k]:.3f}' if isinstance(metrics[k], float) else
                     f'{k}={metrics[k]}' for k in keys)


def compare_main(args=None):
    ap = argparse.ArgumentParser(description='Kaydedilen haritayi gercek haritayla karsilastir')
    ap.add_argument('map_yaml')
    ap.add_argument('--layout', default=_share('worlds', 'apartment.layout.yaml'))
    ap.add_argument('--name', default=None, help='sonuc adi (varsayilan: dosya adi)')
    ap.add_argument('--out-dir', default=RESULTS_DIR)
    ap.add_argument('--tol', type=int, default=1, help='hucre toleransi (0..3)')
    a = ap.parse_args(args)
    if not 0 <= a.tol <= 3:
        ap.error('--tol 0..3 olmali')
    grid, res, origin = load_map(os.path.expanduser(a.map_yaml))
    lay = load_layout(a.layout)
    name = _safe_name(a.name or os.path.splitext(os.path.basename(a.map_yaml))[0])
    metrics, gt = compare(grid, res, origin, lay, a.tol)
    os.makedirs(a.out_dir, exist_ok=True)
    png = os.path.join(a.out_dir, f'{name}_fark.png')
    _save_figure(diff_image(grid, gt, a.tol), res, origin, name, metrics, png)
    _append_csv(os.path.join(a.out_dir, 'karsilastirma.csv'), {'ad': name, **metrics})
    print(f'{name}: {_fmt(metrics)}\nfark goruntusu: {png}')


# ------------------------------------------------------------------ map_from_bag
def read_bag(uri: str, scan_topic='/scan', pose_topic='/ground_truth/odom'):
    """Bag'den taramalari ve pozlari okur (rosbag2_py)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    from ra4_mapping.grid_mapping import stamp_to_sec, yaw_from_quaternion

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=uri, storage_id=''),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    for topic in (scan_topic, pose_topic):
        if topic not in types:
            raise SystemExit(f'bag icinde {topic} yok (kayitta bu konuyu ekleyin)')
    reader.set_filter(rosbag2_py.StorageFilter(topics=[scan_topic, pose_topic]))
    scan_cls, pose_cls = get_message(types[scan_topic]), get_message(types[pose_topic])
    scans, poses = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == scan_topic:
            m = deserialize_message(data, scan_cls)
            scans.append((stamp_to_sec(m.header.stamp), np.array(m.ranges, dtype=float),
                          m.angle_min, m.angle_increment, m.range_min, m.range_max))
        else:
            m = deserialize_message(data, pose_cls)
            p = m.pose.pose
            poses.append((stamp_to_sec(m.header.stamp), p.position.x, p.position.y,
                          yaw_from_quaternion(p.orientation)))
    return scans, sorted(poses)


def replay(scans, poses, params: MapperParams, laser, tolerance=0.1) -> LogOddsGrid:
    """Taramalari pozlarla eslestirip haritalar (canli dugumle ayni cekirdek)."""
    grid = LogOddsGrid(params)
    if not poses:
        return grid
    pt = np.array([p[0] for p in poses])
    px = np.array([p[1] for p in poses])
    py = np.array([p[2] for p in poses])
    pa = np.unwrap(np.array([p[3] for p in poses]))
    for t, ranges, amin, ainc, rmin, rmax in scans:
        i = int(np.searchsorted(pt, t))
        lo, hi = max(i - 1, 0), min(i, len(pt) - 1)
        if min(abs(pt[lo] - t), abs(pt[hi] - t)) > tolerance:
            grid.skipped += 1
            continue
        x, y, a = np.interp(t, pt, px), np.interp(t, pt, py), np.interp(t, pt, pa)
        sx, sy, syaw = sensor_pose(x, y, a, *laser)
        grid.update(sx, sy, syaw, ranges, amin, ainc, rmin, rmax)
    return grid


def load_variants(path: str) -> dict:
    with open(path, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f) or {}
    if not isinstance(d, dict) or not 1 <= len(d) <= MAX_VARIANTS:
        raise ValueError(f'variants: 1..{MAX_VARIANTS} parametre takimi olmali')
    with open(_share('config', 'mapper.yaml'), 'r', encoding='utf-8') as f:
        base = yaml.safe_load(f)['occupancy_mapper']['ros__parameters']
    fields = set(MapperParams.__dataclass_fields__)
    out = {}
    for name, over in d.items():
        merged = {k: v for k, v in base.items() if k in fields}
        merged.update(over or {})
        out[_safe_name(str(name))] = MapperParams.from_dict(merged)
    return out


def bag_main(args=None):
    from ra4_mapping.grid_mapping import load_laser_offset
    ap = argparse.ArgumentParser(description='Kayitli surusu farkli parametrelerle haritala')
    ap.add_argument('bag', help='ros2 bag klasoru')
    ap.add_argument('--variants', default=_share('config', 'variants.yaml'))
    ap.add_argument('--layout', default=_share('worlds', 'apartment.layout.yaml'))
    ap.add_argument('--out-dir', default=os.path.join(RESULTS_DIR, 'karsilastirma'))
    a = ap.parse_args(args)
    bag = os.path.expanduser(a.bag.strip())
    if not bag or not os.path.isdir(bag):
        raise SystemExit(f'Kayit klasoru bulunamadi: {a.bag!r} (ros2 bag record -o ile verilen klasor)')
    scans, poses = read_bag(bag)
    if not scans or not poses:
        raise SystemExit('Kayitta tarama ya da poz yok: /scan ve /ground_truth/odom kaydedilmeli')
    print(f'{len(scans)} tarama, {len(poses)} poz okundu')
    run_variants(scans, poses, load_variants(a.variants), load_layout(a.layout),
                 load_laser_offset(_share('config', 'rover.yaml')), a.out_dir)


def run_variants(scans, poses, variants: dict, layout, laser, out_dir):
    os.makedirs(out_dir, exist_ok=True)
    rows = []
    for name, params in variants.items():
        t0 = time.perf_counter()
        grid = replay(scans, poses, params, laser)
        dt = time.perf_counter() - t0
        occ = grid.occupancy()
        save_map(os.path.join(out_dir, name), occ, params.resolution,
                 (params.origin_x, params.origin_y))
        tri = trinary(occ, params.occ_threshold, params.free_threshold)
        metrics, gt = compare(tri, params.resolution, (params.origin_x, params.origin_y), layout)
        metrics['ms_tarama'] = 1000.0 * dt / max(grid.scans, 1)
        _save_figure(diff_image(tri, gt), params.resolution, (params.origin_x, params.origin_y),
                     name, metrics, os.path.join(out_dir, f'{name}_fark.png'))
        rows.append({'ad': name, **metrics})
        print(f'{name}: {_fmt(metrics)}  ({metrics["ms_tarama"]:.1f} ms/tarama)')
    with open(os.path.join(out_dir, 'karsilastirma.csv'), 'w', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    print(f'sonuclar: {out_dir}')
    return rows

