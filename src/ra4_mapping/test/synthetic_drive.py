"""Testler icin Gazebo'suz surus: duzen geometrisinde gurultusuz lazer ve gercek poz uretir.

Robot ara noktalar arasinda once yerinde doner, sonra duz gider (diferansiyel surus).
Pozlar 50 Hz, taramalar 10 Hz uretilir; lazer ofseti rover.yaml'daki gibidir.
"""
import math

import numpy as np

from ra4_mapping.grid_mapping import sensor_pose
from ra4_mapping.layout import raycast, _segments

# Butun odalari dolasan yol (kapilardan gecer, mobilyalara >= 0.3 m pay birakir)
WAYPOINTS = [
    (-5.0, 0.0), (-3.55, 0.0), (-3.55, 1.3), (-2.8, 1.5), (-2.4, 2.8), (-2.8, 1.5),
    (-5.3, 1.3), (-5.3, 2.3), (-5.3, 1.3), (-3.55, 1.3), (-3.55, 0.0), (0.75, 0.0), (0.75, 1.5), (-0.4, 1.5), (1.5, 1.35), (1.62, 2.1),
    (1.95, 2.45), (1.95, 3.05), (3.0, 3.05), (3.4, 2.0), (5.2, 2.0), (4.25, 1.2), (4.25, 0.0),
    (5.5, 0.0), (1.6, 0.0), (1.6, -1.25), (5.2, -1.25), (5.35, -3.5), (5.35, -2.65), (4.0, -2.65),
    (3.0, -3.4),
    (2.6, -1.6), (1.3, -1.6), (1.0, -3.3), (-1.4, -1.5), (1.6, -1.0), (1.6, 0.0),
    (-4.15, 0.0), (-4.15, -1.5), (-5.3, -1.5), (-5.3, -2.9), (-2.5, -2.9), (-2.5, -1.4),
    (-4.15, -1.4), (-4.15, 0.0), (-5.0, 0.0),
]
LASER = (0.08, 0.0, 0.0)
ROBOT_RADIUS = 0.2


def path_clear(layout, waypoints=WAYPOINTS, radius=ROBOT_RADIUS, step=0.05):
    """Yol boyunca robot dairesi bir engele degiyor mu? Degen ilk noktayi dondurur."""
    ring = [(radius * math.cos(a), radius * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 16)]
    for (x0, y0), (x1, y1) in zip(waypoints, waypoints[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for k in range(n + 1):
            x, y = x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n
            for ox, oy in ring + [(0.0, 0.0)]:
                if layout.occupied(x + ox, y + oy):
                    return (x, y)
    return None


def drive(layout, waypoints=WAYPOINTS, v=0.4, w=1.2, pose_rate=50.0, scan_rate=10.0,
          samples=360, range_min=0.12, range_max=8.0):
    """(taramalar, pozlar): read_bag ile ayni bicim."""
    poses, t, dt = [], 0.0, 1.0 / pose_rate
    x, y = waypoints[0]
    yaw = math.atan2(waypoints[1][1] - y, waypoints[1][0] - x)
    poses.append((t, x, y, yaw))
    for tx, ty in waypoints[1:]:
        target = math.atan2(ty - y, tx - x)
        while True:                                   # yerinde don
            err = math.atan2(math.sin(target - yaw), math.cos(target - yaw))
            if abs(err) < 1e-6:
                break
            yaw += math.copysign(min(abs(err), w * dt), err)
            t += dt
            poses.append((t, x, y, yaw))
        dist = math.hypot(tx - x, ty - y)
        n = max(1, int(math.ceil(dist / (v * dt))))
        sx, sy = x, y
        for k in range(1, n + 1):                     # duz git
            x, y = sx + (tx - sx) * k / n, sy + (ty - sy) * k / n
            t += dt
            poses.append((t, x, y, yaw))
    seg = _segments(layout)
    inc = 2 * math.pi / samples
    rel = -math.pi + np.arange(samples) * inc
    scans, every = [], int(round(pose_rate / scan_rate))
    for i in range(0, len(poses), every):
        pt, px, py, pa = poses[i]
        lx, ly, la = sensor_pose(px, py, pa, *LASER)
        r = raycast(layout, lx, ly, la + rel, range_max, segments=seg)
        scans.append((pt, r, -math.pi, inc, range_min, range_max))
    return scans, poses
