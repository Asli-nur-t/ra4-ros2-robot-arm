"""thermal_core birim testleri (ROS gerektirmez: pytest ya da colcon test)."""
import math
import os
import random

import pytest

from ra4_thermal.thermal_core import (ProbeHeights, ProbeMonitor, HysteresisClassifier,
                                      Kalman1D, SensorModel, ThermalObject, generate_scene,
                                      load_scene, plan_joint_targets, save_scene,
                                      scene_from_dict, surface_distance)

HERE = os.path.dirname(__file__)
GEOMETRY = os.path.join(HERE, '..', '..', 'ra4_description', 'config', 'geometry.yaml')
DEFAULT_SCENE = os.path.join(HERE, '..', 'config', 'scene_default.yaml')


def _obj(temp=80.0, label='hot', x=0.4, y=0.0):
    return ThermalObject('obj_1', x, y, 0.035, 0.08, temp, label)


# ------------------------------------------------------------ sensor modeli
def test_surface_distance_cylinder():
    o = _obj()
    assert surface_distance((0.4, 0.0, 0.10), o) == pytest.approx(0.02)       # tepeden
    assert surface_distance((0.4 + 0.035 + 0.05, 0.0, 0.04), o) == pytest.approx(0.05)  # yandan
    assert surface_distance((0.4, 0.0, 0.04), o) == 0.0                        # icinde


def test_sensor_invalid_outside_range():
    m = SensorModel(detection_range=0.12, decay_length=0.06, noise_std=0.0)
    o = _obj()
    assert m.true_reading((0.4, 0.0, 0.08 + 0.13), [o], 22.0) is None
    assert m.true_reading((0.4, 0.0, 0.08 + 0.11), [o], 22.0) is not None


def test_sensor_monotonic_with_distance():
    m = SensorModel(noise_std=0.0)
    o = _obj(temp=80.0)
    readings = [m.true_reading((0.4, 0.0, 0.08 + d), [o], 22.0) for d in (0.10, 0.06, 0.02, 0.0)]
    assert readings == sorted(readings)
    assert readings[-1] == pytest.approx(80.0)


def test_sensor_noise_statistics():
    m = SensorModel(noise_std=1.0)
    o = _obj(temp=30.0, label='warm')
    rng = random.Random(1)
    p = (0.4, 0.0, 0.10)
    true = m.true_reading(p, [o], 22.0)
    xs = [m.measure(p, [o], 22.0, rng) - true for _ in range(5000)]
    mean = sum(xs) / len(xs)
    std = math.sqrt(sum((v - mean) ** 2 for v in xs) / len(xs))
    assert abs(mean) < 0.05 and abs(std - 1.0) < 0.05


# ------------------------------------------------------------ filtre ve histerezis
def test_kalman_reduces_noise():
    k = Kalman1D(process_var=0.05, measurement_var=1.0)
    rng = random.Random(2)
    est = [k.step(30.0 + rng.gauss(0, 1.0)) for _ in range(400)][100:]
    std = math.sqrt(sum((e - 30.0) ** 2 for e in est) / len(est))
    assert std < 0.4


def test_hysteresis_needs_confirmation_and_has_band():
    c = HysteresisClassifier(confirm=3)
    assert [c.update(t) for t in (46, 46)] == ['normal', 'normal']   # 2 olcum yetmez
    assert c.update(46) == 'hot'                                      # 3. olcumde gecer
    assert c.update(43) == 'hot'                                      # 42-45 bandinda kalir
    assert [c.update(41) for _ in range(3)][-1] == 'normal'


def test_hysteresis_rejects_bad_thresholds():
    with pytest.raises(ValueError):
        HysteresisClassifier(hot_on=40, hot_off=42)


# ------------------------------------------------------------ uctan uca karar (cevrimdisi)
def _simulate_probe(obj, rng, noise=1.0, descent_s=5.0, rate=20.0, heights=ProbeHeights()):
    """Uc efektor nesnenin uzerinden asagi inerken ProbeMonitor'un kararini dondurur."""
    sensor = SensorModel(noise_std=noise)
    mon = ProbeMonitor(Kalman1D(0.5, max(noise, 0.3) ** 2), HysteresisClassifier(), 20)
    n = int(descent_s * rate)
    for i in range(n + 1):
        d = heights.approach + (heights.probe - heights.approach) * i / n
        z = sensor.measure((obj.x, obj.y, obj.top_z + d), [obj], 22.0, rng)
        dec = mon.add(z, at_bottom=False)
        if dec:
            return dec, d
    for _ in range(200):
        z = sensor.measure((obj.x, obj.y, obj.top_z + heights.probe), [obj], 22.0, rng)
        dec = mon.add(z, at_bottom=True)
        if dec:
            return dec, heights.probe
    return None, heights.probe


@pytest.mark.parametrize('label', ['hot', 'cold', 'warm'])
def test_offline_classification_accuracy(label):
    from ra4_thermal.thermal_core import CLASS_TEMPERATURE_RANGES
    rng = random.Random(42)
    lo, hi = CLASS_TEMPERATURE_RANGES[label]
    correct = 0
    for _ in range(300):
        o = _obj(temp=rng.uniform(lo, hi), label=label)
        dec, _ = _simulate_probe(o, rng)
        correct += dec == label
    assert correct == 300


def test_hotter_object_triggers_reflex_earlier():
    rng = random.Random(3)
    _, d_hot = _simulate_probe(_obj(temp=95.0), rng, noise=0.0)
    _, d_warmish = _simulate_probe(_obj(temp=70.0), rng, noise=0.0)
    assert d_hot > d_warmish   # daha sicak -> daha uzaktan geri cekilir


def test_robust_to_double_noise():
    rng = random.Random(5)
    ok = sum(_simulate_probe(_obj(temp=32.0, label='warm'), rng, noise=2.0)[0] == 'warm'
             for _ in range(200))
    assert ok >= 198


# ------------------------------------------------------------ senaryo
def test_generated_scene_valid_and_reachable():
    from ra4_control.kinematics import load_geometry
    geom = load_geometry(GEOMETRY)
    for seed in range(1, 21):
        s = generate_scene(seed)
        assert [o.label for o in s.objects].count('hot') == 2
        assert [o.label for o in s.objects].count('cold') == 2
        assert [o.label for o in s.objects].count('warm') == 2
        for i, a in enumerate(s.objects):
            plan_joint_targets(a, geom)                    # ValueError atmamali
            for b in s.objects[i + 1:]:
                assert math.hypot(a.x - b.x, a.y - b.y) >= 0.20


def test_generate_is_deterministic():
    a, b = generate_scene(7), generate_scene(7)
    assert [(o.x, o.temperature) for o in a.objects] == [(o.x, o.temperature) for o in b.objects]


def test_scene_roundtrip(tmp_path):
    s = generate_scene(3)
    p = tmp_path / 'scene.yaml'
    save_scene(s, str(p))
    s2 = load_scene(str(p))
    assert s2.name == s.name and len(s2.objects) == 6 and s2.seed == 3


def test_default_scene_loads():
    s = load_scene(DEFAULT_SCENE)
    assert len(s.objects) >= 6


@pytest.mark.parametrize('bad', [
    {'objects': []},
    {'objects': [{'name': 'a b', 'x': 0.4, 'y': 0, 'temperature': 50, 'label': 'hot'}]},
    {'objects': [{'name': 'o', 'x': 5.0, 'y': 0, 'temperature': 50, 'label': 'hot'}]},
    {'objects': [{'name': 'o', 'x': 0.4, 'y': 0, 'temperature': 'nan', 'label': 'hot'}]},
    {'objects': [{'name': 'o', 'x': 0.4, 'y': 0, 'temperature': 50, 'label': 'lava'}]},
])
def test_scene_validation_rejects_bad_input(bad):
    with pytest.raises(ValueError):
        scene_from_dict(bad)
