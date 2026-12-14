"""Gurultuye dayaniklilik calismasi (ROS gerektirmez).

Karar katmanlarinin her birinin katkisini olcer: ham olcum, yalniz Kalman,
Kalman + simetrik histerezis + onay, Kalman + refleks icin dar histerezis (varsayilan).
Zor durum: hissedilen sicaklik kademe sinirinin 'margin' C otesinde (sinirin iki yani).

    ros2 run ra4_thermal thermal_noise_study
    ros2 run ra4_thermal thermal_noise_study --trials 300 --seed 7
"""
import argparse
import math
import random

from ra4_thermal.thermal_core import (DEFAULT_BOUNDARIES, LABELS, REFLEX_LABELS, Kalman1D,
                                      LevelClassifier, MotionHeights, ProbeMonitor, SensorModel,
                                      ThermalObject, plain_level)

AMBIENT = 22.0
CONFIGS = ('ham', 'kalman', 'simetrik', 'varsayilan')


def _monitor(cfg, noise):
    kal = Kalman1D(0.5, noise ** 2)
    if cfg == 'kalman':
        clf = LevelClassifier(hysteresis=0.0, confirm=1, reflex_hysteresis=0.0)
    elif cfg == 'simetrik':
        clf = LevelClassifier(hysteresis=1.5, confirm=4, reflex_hysteresis=None)
    else:
        clf = LevelClassifier(hysteresis=1.5, confirm=4, reflex_hysteresis=0.5)
    return ProbeMonitor(kal, clf, 20)


def probe_once(obj, cfg, noise, rng, rate=20.0, descent_s=5.0, settle=200):
    """Inis + olcum yuksekligi; karar etiketini dondurur."""
    sensor, h = SensorModel(noise_std=noise), MotionHeights()
    mon = None if cfg == 'ham' else _monitor(cfg, noise)
    n = int(descent_s * rate)
    for i in range(n + 1 + settle):
        bottom = i > n
        d = h.probe if bottom else h.approach + (h.probe - h.approach) * i / n
        z = sensor.measure((obj.x, obj.y, obj.top_z + d), [obj], AMBIENT, rng)
        if mon is None:                      # ham: tek olcumle karar
            if z is None:
                continue
            lab = LABELS[plain_level(z)]
            if lab in REFLEX_LABELS or bottom:
                return lab
            continue
        dec = mon.add(z, bottom)
        if dec:
            return dec
    return None


def study(margin, noise, trials, seed):
    w = math.exp(-MotionHeights().probe / 0.06)
    cases = []
    for k, b in enumerate(DEFAULT_BOUNDARIES):
        cases += [(b - margin, LABELS[k]), (b + margin, LABELS[k + 1])]
    rows = {}
    for cfg in CONFIGS:
        rng = random.Random(seed)
        wrong = false_reflex = missed = n_reflex = 0
        for felt, label in cases:
            obj = ThermalObject('o', 0.4, 0.0, 0.025, 0.07, AMBIENT + (felt - AMBIENT) / w, label)
            for _ in range(trials):
                dec = probe_once(obj, cfg, noise, rng)
                wrong += dec != label
                if label in REFLEX_LABELS:
                    n_reflex += 1
                    missed += dec not in REFLEX_LABELS
                else:
                    false_reflex += dec in REFLEX_LABELS
        total = len(cases) * trials
        rows[cfg] = (100.0 * wrong / total, false_reflex, missed, n_reflex, total)
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--trials', type=int, default=300)
    ap.add_argument('--seed', type=int, default=7)
    a = ap.parse_args(argv)
    if not 1 <= a.trials <= 10000:
        ap.error('--trials 1..10000 olmali')
    for margin, noise in ((3.5, 1.0), (3.5, 2.0), (2.0, 1.0)):
        print(f'\n# sinira uzaklik {margin} C, sigma {noise} C, durum basina {a.trials} deneme')
        print(f'{"yapilandirma":12s} {"yanlis %":>9s} {"yanlis refleks":>15s} {"kacirilan refleks":>18s}')
        for cfg, (pct, fr, miss, nr, tot) in study(margin, noise, a.trials, a.seed).items():
            print(f'{cfg:12s} {pct:9.2f} {fr:>15d} {f"{miss}/{nr}":>18s}')


if __name__ == '__main__':
    main()
