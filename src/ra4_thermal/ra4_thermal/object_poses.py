"""Nesne konumlarinin guncel kopyasi (tasinan nesneler yer degistirir).

object_carrier her konum degisikliginde /ra4/thermal/object_pose konusuna JSON yayinlar:
    {"object": "obj_3", "x": -0.23, "y": 0.33, "z0": 0.004}
Sensor, karar node'u ve gorsellestirici bu sinifla kendi kopyalarini gunceller.
"""
from __future__ import annotations

import json
import math

from ra4_thermal.thermal_core import ThermalObject, with_position

MAX_MSG_BYTES = 1024


def pose_message(name: str, x: float, y: float, z0: float) -> str:
    return json.dumps({'object': name, 'x': round(x, 5), 'y': round(y, 5), 'z0': round(z0, 5)})


class ObjectPoseTracker:

    def __init__(self, objects):
        self._objects = {o.name: o for o in objects}

    @property
    def objects(self) -> list:
        return list(self._objects.values())

    def get(self, name: str) -> ThermalObject | None:
        return self._objects.get(name)

    def update_from_json(self, text: str) -> bool:
        """Gecersiz/bilinmeyen mesajlari sessizce reddeder (allowlist + aralik kontrolu)."""
        if not isinstance(text, str) or len(text) > MAX_MSG_BYTES:
            return False
        try:
            d = json.loads(text)
            name = d['object']
            x, y, z0 = float(d['x']), float(d['y']), float(d['z0'])
        except (ValueError, KeyError, TypeError):
            return False
        if name not in self._objects:
            return False
        if not all(math.isfinite(v) for v in (x, y, z0)):
            return False
        if not (-1.0 <= x <= 1.0 and -1.0 <= y <= 1.0 and -0.05 <= z0 <= 1.0):
            return False
        self._objects[name] = with_position(self._objects[name], x, y, z0)
        return True
