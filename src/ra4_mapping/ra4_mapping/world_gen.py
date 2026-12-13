"""Duzen dosyasindan Gazebo dunyasi ve gercek harita uretir.

  ros2 run ra4_mapping make_world --out-dir ~/ra4_ws/src/ra4_mapping
yazilanlar: <out>/worlds/<ad>.sdf, <out>/maps/ground_truth.pgm|yaml (0.05 m)
"""
from __future__ import annotations

import argparse
import math
import os

from ra4_mapping.layout import Layout, ground_truth_grid, load_layout, spec_around
from ra4_mapping.map_io import save_map

FURNITURE_COLORS = {
    'sofa': '0.35 0.45 0.70', 'coffee_table': '0.55 0.40 0.25', 'bookshelf': '0.45 0.30 0.20',
    'bed': '0.75 0.75 0.85', 'wardrobe': '0.50 0.35 0.25', 'desk': '0.60 0.45 0.30',
    'counter': '0.80 0.80 0.80', 'kitchen_table': '0.60 0.45 0.30',
}
DEFAULT_BOX_COLOR = '0.70 0.55 0.35'
CYLINDER_COLOR = '0.65 0.65 0.68'
WALL_COLOR = '0.88 0.85 0.78'


def _f(v: float) -> str:
    return f'{v:.4f}'.rstrip('0').rstrip('.') if abs(v) > 1e-9 else '0'


def _material(rgb: str) -> str:
    return (f'<material><ambient>{rgb} 1</ambient><diffuse>{rgb} 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def _box_geom(lx, ly, lz):
    return f'<geometry><box><size>{_f(lx)} {_f(ly)} {_f(lz)}</size></box></geometry>'


def world_sdf(lay: Layout) -> str:
    walls = []
    for w in lay.walls:
        pose = f'{_f(w.cx)} {_f(w.cy)} {_f(w.height / 2)} 0 0 {_f(w.yaw)}'
        geom = _box_geom(w.lx, w.ly, w.height)
        walls.append(
            f'        <collision name="{w.name}_c"><pose>{pose}</pose>{geom}</collision>\n'
            f'        <visual name="{w.name}_v"><pose>{pose}</pose>{geom}'
            f'{_material(WALL_COLOR)}</visual>')
    models = []
    for b in lay.boxes:
        geom = _box_geom(b.lx, b.ly, b.height)
        color = FURNITURE_COLORS.get(b.name, DEFAULT_BOX_COLOR)
        models.append(f'''    <model name="{b.name}">
      <static>true</static>
      <pose>{_f(b.cx)} {_f(b.cy)} {_f(b.height / 2)} 0 0 {_f(b.yaw)}</pose>
      <link name="link">
        <collision name="c">{geom}</collision>
        <visual name="v">{geom}{_material(color)}</visual>
      </link>
    </model>''')
    for c in lay.cylinders:
        geom = (f'<geometry><cylinder><radius>{_f(c.r)}</radius>'
                f'<length>{_f(c.height)}</length></cylinder></geometry>')
        models.append(f'''    <model name="{c.name}">
      <static>true</static>
      <pose>{_f(c.cx)} {_f(c.cy)} {_f(c.height / 2)} 0 0 0</pose>
      <link name="link">
        <collision name="c">{geom}</collision>
        <visual name="v">{geom}{_material(CYLINDER_COLOR)}</visual>
      </link>
    </model>''')
    nl = '\n'
    return f'''<?xml version="1.0"?>
<!--
  RA4 haritalama dunyasi "{lay.name}" (BLMU7619 final, Soru 2).
  BU DOSYA URETILMISTIR: worlds/apartment.layout.yaml'i degistirip
  "ros2 run ra4_mapping make_world" ile yeniden uretin.
  Kaynak: ders projesi icin kendi tasarimimiz; odali ve koridorlu 12 m x 8 m daire.
  Statik dunya: tum duvar ve mobilyalar static. Golgeler yazilimsal render yukunu azaltmak
  icin kapali. gpu_lidar icin Sensors sistemi (ogre2) gerekli.
-->
<sdf version="1.10">
  <world name="{lay.name}">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.75 0.80 0.85 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.3 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
        <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>{_material('0.55 0.55 0.52')}</visual>
      </link>
    </model>

    <model name="apartment_walls">
      <static>true</static>
      <link name="walls">
{nl.join(walls)}
      </link>
    </model>

{nl.join(models)}
  </world>
</sdf>
'''


def main(args=None):
    from ra4_mapping.map_tools import _share
    ap = argparse.ArgumentParser(description='Duzen dosyasindan Gazebo dunyasi ve gercek harita')
    ap.add_argument('--layout', default=_share('worlds', 'apartment.layout.yaml'))
    ap.add_argument('--out-dir', default='.', help='worlds/ ve maps/ bu klasorun altina yazilir')
    ap.add_argument('--resolution', type=float, default=0.05)
    a = ap.parse_args(args)
    if not 0.01 <= a.resolution <= 1.0:
        ap.error('cozunurluk 0.01..1.0 m olmali')
    lay = load_layout(a.layout)
    wdir, mdir = os.path.join(a.out_dir, 'worlds'), os.path.join(a.out_dir, 'maps')
    os.makedirs(wdir, exist_ok=True)
    sdf_path = os.path.join(wdir, f'{lay.name}.sdf')
    with open(sdf_path, 'w', encoding='utf-8') as f:
        f.write(world_sdf(lay))
    spec = spec_around(lay, a.resolution)
    grid = ground_truth_grid(lay, spec)
    pgm, yml = save_map(os.path.join(mdir, 'ground_truth'), grid, spec.resolution,
                        (spec.origin_x, spec.origin_y))
    print(f'dunya: {sdf_path}\ngercek harita: {yml} ({spec.width}x{spec.height} hucre, '
          f'{spec.resolution} m)')
    start = lay.robot_start
    print(f'robot baslangici: x={start[0]} y={start[1]} yaw={math.degrees(start[2]):.0f} derece')


if __name__ == '__main__':
    main()
