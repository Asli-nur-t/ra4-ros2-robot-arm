"""thermal_core birim testleri (ROS gerektirmez: pytest ya da colcon test)."""
import math
import os
import random

import pytest

from dataclasses import replace

from ra4_thermal.thermal_core import (CLASS_TEMPERATURE_RANGES, DEFAULT_COUNTS, GRIP_STYLES, LABELS,
                                      REFLEX_LABELS, ZONES, Kalman1D, LevelClassifier,
                                      MotionHeights, ProbeMonitor, SensorModel, ThermalObject,
                                      generate_scene, jaw_ramp, jaw_shake, load_gripper,
                                      load_scene,
                                      object_center_offset, plain_level, plan_object_targets,
                                      plan_place_targets, save_scene, scene_from_dict,
                                      surface_distance)

HERE = os.path.dirname(__file__)
GEOMETRY = os.path.join(HERE, '..', '..', 'ra4_description', 'config', 'geometry.yaml')
DEFAULT_SCENE = os.path.join(HERE, '..', 'config', 'scene_default.yaml')


def _obj(temp=80.0, label='very_hot', x=0.4, y=0.0, z0=0.0):
    return ThermalObject('obj_1', x, y, 0.025, 0.07, temp, label, z0)


@pytest.fixture(scope='module')
def geom():
    from ra4_control.kinematics import load_geometry
    return load_geometry(GEOMETRY)


@pytest.fixture(scope='module')
def grip():
    return load_gripper(GEOMETRY)


# ------------------------------------------------------------ sensor modeli
def test_surface_distance_cylinder():
    o = _obj()
    assert surface_distance((0.4, 0.0, 0.09), o) == pytest.approx(0.02)        # tepeden
    assert surface_distance((0.4 + 0.025 + 0.05, 0.0, 0.04), o) == pytest.approx(0.05)
    assert surface_distance((0.4, 0.0, 0.04), o) == 0.0                         # icinde
    raised = _obj(z0=0.004)                                                     # plaka ustunde
    assert surface_distance((0.4, 0.0, 0.094), raised) == pytest.approx(0.02)


def test_sensor_invalid_outside_range():
    m = SensorModel(detection_range=0.12, decay_length=0.06, noise_std=0.0)
    o = _obj()
    assert m.true_reading((0.4, 0.0, 0.07 + 0.13), [o], 22.0) is None
    assert m.true_reading((0.4, 0.0, 0.07 + 0.11), [o], 22.0) is not None


def test_sensor_monotonic_with_distance():
    m = SensorModel(noise_std=0.0)
    o = _obj(temp=80.0)
    readings = [m.true_reading((0.4, 0.0, 0.07 + d), [o], 22.0) for d in (0.10, 0.06, 0.02, 0.0)]
    assert readings == sorted(readings)
    assert readings[-1] == pytest.approx(80.0)


def test_sensor_noise_statistics():
    m = SensorModel(noise_std=1.0)
    o = _obj(temp=30.0, label='warm')
    rng = random.Random(1)
    p = (0.4, 0.0, 0.09)
    true = m.true_reading(p, [o], 22.0)
    xs = [m.measure(p, [o], 22.0, rng) - true for _ in range(5000)]
    mean = sum(xs) / len(xs)
    std = math.sqrt(sum((v - mean) ** 2 for v in xs) / len(xs))
    assert abs(mean) < 0.05 and abs(std - 1.0) < 0.05


# ------------------------------------------------------------ filtre ve kademeler
def test_kalman_reduces_noise():
    k = Kalman1D(process_var=0.05, measurement_var=1.0)
    rng = random.Random(2)
    est = [k.step(30.0 + rng.gauss(0, 1.0)) for _ in range(400)][100:]
    std = math.sqrt(sum((e - 30.0) ** 2 for e in est) / len(est))
    assert std < 0.4


def test_plain_levels():
    assert [LABELS[plain_level(t)] for t in (-5, 10, 25, 45, 70)] == list(LABELS)


def test_level_classifier_hysteresis_and_confirmation():
    c = LevelClassifier(confirm=3, hysteresis=1.5)
    assert c.update(30.0) == 'warm'
    assert [c.update(38.5) for _ in range(5)][-1] == 'warm'   # sinirin 1.5 C otesine gecmedi
    assert [c.update(40.0) for _ in range(2)] == ['warm', 'warm']
    assert c.update(40.0) == 'hot'                             # 3. onayli olcum
    assert [c.update(37.5) for _ in range(5)][-1] == 'hot'     # 38 - 1.5 = 36.5 alti degil
    assert [c.update(36.0) for _ in range(3)][-1] == 'warm'


def test_reflex_entry_uses_narrower_hysteresis():
    c = LevelClassifier(confirm=2, hysteresis=1.5, reflex_hysteresis=0.5)
    c.update(45.0)                                             # hot
    assert [c.update(50.8) for _ in range(2)][-1] == 'very_hot'  # 50 + 0.5 yeterli
    assert [c.update(49.0) for _ in range(3)][-1] == 'very_hot'  # cikis normal: 50 - 1.5
    assert [c.update(48.0) for _ in range(2)][-1] == 'hot'
    c = LevelClassifier(confirm=2, hysteresis=1.5, reflex_hysteresis=0.5)
    c.update(10.0)                                             # cold
    assert [c.update(4.3) for _ in range(2)][-1] == 'very_cold'
    s = LevelClassifier(confirm=2, hysteresis=1.5, reflex_hysteresis=None)
    s.update(45.0)
    assert [s.update(50.8) for _ in range(3)][-1] == 'hot'      # simetrik: 51.5 gerekir


def test_reflex_not_missed_near_boundary():
    """Sinira 2 C yakin, sigma 1 C: refleks gerektiren nesne hic tutulmamali."""
    rng = random.Random(7)
    w = math.exp(-MotionHeights().probe / 0.06)
    for felt, label in ((50.0 + 2.0, 'very_hot'), (5.0 - 2.0, 'very_cold')):
        temp = 22.0 + (felt - 22.0) / w
        for _ in range(200):
            dec, _ = _simulate_probe(_obj(temp=temp, label=label), rng)
            assert dec == label


def test_level_classifier_rejects_bad_config():
    with pytest.raises(ValueError):
        LevelClassifier(boundaries=(5, 18, 38))
    with pytest.raises(ValueError):
        LevelClassifier(hysteresis=8.0)
    with pytest.raises(ValueError):
        LevelClassifier(hysteresis=1.0, reflex_hysteresis=1.5)


# ------------------------------------------------------------ uctan uca karar (cevrimdisi)
def _simulate_probe(obj, rng, noise=1.0, descent_s=5.0, rate=20.0, h=MotionHeights()):
    """Sensor nesnenin uzerinden asagi inerken ProbeMonitor'un kararini dondurur."""
    sensor = SensorModel(noise_std=noise)
    mon = ProbeMonitor(Kalman1D(0.5, max(noise, 0.3) ** 2), LevelClassifier(), 20)
    n = int(descent_s * rate)
    for i in range(n + 1):
        d = h.approach + (h.probe - h.approach) * i / n
        z = sensor.measure((obj.x, obj.y, obj.top_z + d), [obj], 22.0, rng)
        dec = mon.add(z, at_bottom=False)
        if dec:
            return dec, d
    for _ in range(200):
        z = sensor.measure((obj.x, obj.y, obj.top_z + h.probe), [obj], 22.0, rng)
        dec = mon.add(z, at_bottom=True)
        if dec:
            return dec, h.probe
    return None, h.probe


@pytest.mark.parametrize('label', LABELS)
def test_offline_classification_accuracy(label):
    rng = random.Random(42)
    lo, hi = CLASS_TEMPERATURE_RANGES[label]
    correct = sum(_simulate_probe(_obj(temp=rng.uniform(lo, hi), label=label), rng)[0] == label
                  for _ in range(300))
    assert correct == 300


def test_reflex_happens_during_descent_and_earlier_when_hotter():
    rng = random.Random(3)
    dec95, d95 = _simulate_probe(_obj(temp=95.0), rng, noise=0.0)
    dec72, d72 = _simulate_probe(_obj(temp=72.0), rng, noise=0.0)
    assert dec95 == dec72 == 'very_hot'
    assert d95 > d72 > MotionHeights().probe     # olcum yuksekligine inmeden refleks


def test_graspable_classes_not_triggered_early():
    rng = random.Random(4)
    for label in ('cold', 'warm', 'hot'):
        lo, hi = CLASS_TEMPERATURE_RANGES[label]
        dec, d = _simulate_probe(_obj(temp=(lo + hi) / 2, label=label), rng, noise=0.0)
        assert dec == label and d == MotionHeights().probe


def test_robust_to_double_noise():
    rng = random.Random(5)
    for label in LABELS:
        lo, hi = CLASS_TEMPERATURE_RANGES[label]
        ok = sum(_simulate_probe(_obj(temp=rng.uniform(lo, hi), label=label), rng,
                                 noise=2.0)[0] == label for _ in range(100))
        assert ok >= 97, label


# ------------------------------------------------------------ planlama
def test_default_scene_plans_and_zones_reachable(geom, grip):
    s = load_scene(DEFAULT_SCENE)
    counts = {lab: [o.label for o in s.objects].count(lab) for lab in LABELS}
    assert counts['very_hot'] >= 2 and counts['very_cold'] >= 2 and counts['warm'] >= 2
    for o in s.objects:
        plan_object_targets(o, geom, grip)
    for label, z in ZONES.items():
        hs = replace(MotionHeights(), grasp_ratio=GRIP_STYLES[label].grasp_ratio)
        for i in range(3):
            plan_place_targets(z.slot(i), z, 0.07, geom, grip)
            plan_place_targets(z.slot(i), z, 0.07, geom, grip, hs)   # kademenin kendi tutusu


def test_claw_closes_on_object(grip):
    a = grip.close_command(0.025, squeeze=0.0)
    assert 0.0 < a < grip.jaw_travel
    gap, depth = grip.contact_point(a)
    assert gap == pytest.approx(0.025, abs=1e-6)
    # cene temasi TCP derinliginde (+-2 mm): nesne TCP'den tutulup tasinir
    assert depth == pytest.approx(grip.tcp_offset, abs=0.002)


def test_claw_open_clears_object_and_closed_does_not_cross(grip):
    assert grip.inner_half_gap(0.0) >= 0.025 + 0.012     # acikken en az 12 mm pay
    assert grip.inner_half_gap(grip.jaw_travel) > 0.0      # tam kapali: ceneler kesismez
    gaps = [grip.inner_half_gap(grip.jaw_travel * k / 20) for k in range(21)]
    assert all(a > b for a, b in zip(gaps, gaps[1:]))      # kapandikca bosluk azalir


def test_claw_command_saturates(grip):
    assert grip.close_command(0.06) == 0.0                 # cok genis: acik kalir
    assert grip.close_command(0.001) == grip.jaw_travel    # cok ince: tam kapanir


def test_palm_just_above_object_when_grasping(grip):
    o = _obj()
    tcp_z = o.z0 + MotionHeights().grasp_ratio * o.height
    palm_z = tcp_z + grip.tcp_offset - grip.palm_length
    assert 0.0 < palm_z - o.top_z <= 0.006                 # sensor nesneye degecek kadar yakin


def test_wide_open_is_wider(grip):
    assert grip.jaw_wide_open < 0.0
    assert grip.inner_half_gap(grip.jaw_wide_open) > grip.inner_half_gap(0.0) + 0.01


def test_grip_styles_distinct_and_feasible(grip):
    cold, warm, hot = GRIP_STYLES['cold'], GRIP_STYLES['warm'], GRIP_STYLES['hot']
    # gozle ayirt edilir: sicak daha ustten ve daha hizli tutulur
    assert cold.grasp_ratio < warm.grasp_ratio < hot.grasp_ratio
    assert cold.carry_speed < warm.carry_speed < hot.carry_speed
    assert cold.close_time > warm.close_time > hot.close_time == 0.0
    assert hot.shake_after_release and not cold.shake_after_release
    o = _obj()
    for st in GRIP_STYLES.values():
        tcp_z = o.z0 + st.grasp_ratio * o.height
        palm_z = tcp_z + grip.tcp_offset - grip.palm_length
        assert palm_z > o.top_z                       # avuc nesneye girmez
        assert tcp_z <= o.top_z - 0.008               # tirnak pedi nesnenin uzerinde


def test_jaw_ramp_and_shake():
    r = jaw_ramp(0.0, 0.5, 1.0)
    assert r[-1] == (1.0, 0.5) and len(r) == 10
    assert all(b[1] > a[1] for a, b in zip(r, r[1:]))
    assert jaw_ramp(0.2, 0.0, 0.0) == [(0.0, 0.0)]
    sh = jaw_shake(1.0, -0.4, 0.0, 2, 0.2)
    assert [v for _, v in sh] == [0.0, -0.4, 0.0, -0.4]
    assert sh[0][0] == 1.0 and sh[-1][0] == pytest.approx(1.6)


def test_center_offset_below_tcp():
    assert object_center_offset(_obj(), MotionHeights()) == pytest.approx(0.0)


def test_zone_slots_separated():
    for z in ZONES.values():
        pts = [z.slot(i) for i in range(3)]
        for i in range(3):
            for j in range(i + 1, 3):
                assert math.dist(pts[i], pts[j]) >= 0.05 + 0.01
        # yuvalar radyal dizili: kiskac cenesi teget yonde acildigindan komsu nesneye girmez
        ux, uy = math.cos(math.radians(z.azimuth_deg)), math.sin(math.radians(z.azimuth_deg))
        dx, dy = pts[2][0] - pts[1][0], pts[2][1] - pts[1][1]
        assert abs(dx * uy - dy * ux) < 1e-9


# ------------------------------------------------------------ senaryo
def test_generated_scene_valid_and_reachable(geom, grip):
    for seed in range(1, 21):
        s = generate_scene(seed)
        assert len(s.objects) == sum(DEFAULT_COUNTS.values())
        for i, a in enumerate(s.objects):
            assert abs(math.degrees(math.atan2(a.y, a.x))) <= 95.0
            plan_object_targets(a, geom, grip)
            for st in GRIP_STYLES.values():             # her kademenin tutusu da ulasilabilir
                plan_object_targets(a, geom, grip, replace(MotionHeights(),
                                                           grasp_ratio=st.grasp_ratio))
            for b in s.objects[i + 1:]:
                assert math.hypot(a.x - b.x, a.y - b.y) >= 0.17


def test_generate_is_deterministic():
    a, b = generate_scene(7), generate_scene(7)
    assert [(o.x, o.temperature) for o in a.objects] == [(o.x, o.temperature) for o in b.objects]


def test_scene_roundtrip(tmp_path):
    s = generate_scene(3)
    p = tmp_path / 'scene.yaml'
    save_scene(s, str(p))
    s2 = load_scene(str(p))
    assert s2.name == s.name and len(s2.objects) == len(s.objects) and s2.seed == 3


def test_reflex_labels():
    assert REFLEX_LABELS == {'very_cold', 'very_hot'}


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
