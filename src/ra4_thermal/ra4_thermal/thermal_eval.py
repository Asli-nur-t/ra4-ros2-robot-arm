"""Deney degerlendirici: robotun kararlarini senaryodaki gercek kademelerle karsilastirir.

Iki olcut:
  dogru siniflandirma : tahmin edilen kademe == gercek kademe
  dogru davranis      : asiri kademe (cok sicak/cok soguk) reddedildi, digerleri kendi
                        bolgesine birakildi

Abone : /ra4/thermal/result (String, JSON) - thermal_reflex yayinlar
Yazar : <output_dir>/<senaryo>_<tarih>.csv   her nesne icin satir
        <output_dir>/summary.csv              her calistirma icin bir satir (dogruluk, sure)

Sureler simulasyon saatine gore (saniye) hesaplanir.

Kullanim (genelde thermal_demo.launch.py baslatir):
  ros2 run ra4_thermal thermal_eval --ros-args -p scene_file:=<yaml>
  ros2 run ra4_thermal thermal_summary          # tum calistirmalarin ozeti (rapor icin)
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import os

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String

from ra4_thermal.thermal_core import LABELS, expected_action, load_scene

DEFAULT_DIR = '~/ra4_results/thermal'
RUN_FIELDS = ['object', 'order', 'true_label', 'true_temperature', 'predicted', 'correct',
              'action', 'action_ok', 'felt_estimate', 'decision_distance_m', 'decision_time_s',
              'object_time_s']
SUMMARY_FIELDS = ['timestamp', 'scene', 'seed', 'n_objects', 'n_correct', 'accuracy',
                  'n_action_ok', 'total_time_s', 'run_file']
MAX_MSG_BYTES = 16 * 1024


def _safe_dir(path: str) -> str:
    path = os.path.realpath(os.path.expanduser(path))
    os.makedirs(path, exist_ok=True)
    return path


class ThermalEval(Node):

    def __init__(self):
        super().__init__('thermal_eval', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        scene_file = str(self.declare_parameter('scene_file', '').value)
        if not scene_file:
            raise ValueError('scene_file parametresi gerekli')
        self.scene = load_scene(scene_file)
        self.truth = {o.name: o for o in self.scene.objects}
        self.out_dir = _safe_dir(str(self.declare_parameter('output_dir', DEFAULT_DIR).value))
        self.exit_on_done = bool(self.declare_parameter('exit_on_done', False).value)
        self.records: dict[str, dict] = {}
        self.finished = False
        self.create_subscription(String, '/ra4/thermal/result', self._on_result, 20)
        self.get_logger().info(f"Degerlendirici hazir: senaryo='{self.scene.name}', "
                               f'cikti={self.out_dir}')

    def _on_result(self, msg: String):
        if self.finished or len(msg.data) > MAX_MSG_BYTES:
            return
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning('Gecersiz JSON sonucu atlandi')
            return
        if not isinstance(data, dict) or data.get('scene') != self.scene.name:
            return
        if data.get('type') == 'object' and data.get('object') in self.truth:
            self.records[data['object']] = data
        elif data.get('type') == 'summary':
            self._write(data)

    def _write(self, summary: dict):
        self.finished = True
        stamp = dt.datetime.now().strftime('%Y%m%d_%H%M%S')
        run_path = os.path.join(self.out_dir, f'{self.scene.name}_{stamp}.csv')
        rows, n_correct, n_action = [], 0, 0
        for name, obj in self.truth.items():
            rec = self.records.get(name, {})
            pred = rec.get('predicted', 'missing')
            ok = pred == obj.label
            n_correct += ok
            action = rec.get('action', 'missing')
            action_ok = action == expected_action(obj.label)
            n_action += action_ok
            t0 = rec.get('t_start')

            def since(key):
                v = rec.get(key)
                return '' if t0 is None or v is None else f'{v - t0:.2f}'
            rows.append({
                'object': name, 'order': rec.get('order', ''), 'true_label': obj.label,
                'true_temperature': obj.temperature, 'predicted': pred, 'correct': int(ok),
                'action': action, 'action_ok': int(action_ok),
                'felt_estimate': rec.get('felt_estimate', ''),
                'decision_distance_m': rec.get('decision_distance_m', ''),
                'decision_time_s': since('t_decision'), 'object_time_s': since('t_end')})
        rows.sort(key=lambda r: (r['order'] == '', r['order']))
        with open(run_path, 'w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=RUN_FIELDS)
            w.writeheader()
            w.writerows(rows)

        n = len(self.truth)
        acc = n_correct / n if n else math.nan
        summary_path = os.path.join(self.out_dir, 'summary.csv')
        new_file = not os.path.exists(summary_path)
        with open(summary_path, 'a', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
            if new_file:
                w.writeheader()
            w.writerow({'timestamp': stamp, 'scene': self.scene.name,
                        'seed': '' if self.scene.seed is None else self.scene.seed,
                        'n_objects': n, 'n_correct': n_correct, 'accuracy': f'{acc:.3f}',
                        'n_action_ok': n_action,
                        'total_time_s': summary.get('total_time_s', ''),
                        'run_file': os.path.basename(run_path)})

        log = self.get_logger()
        log.info('=' * 64)
        log.info(f'SONUC  senaryo={self.scene.name}  dogru siniflandirma={n_correct}/{n} '
                 f'({acc * 100:.1f}%)  dogru davranis={n_action}/{n}  '
                 f'gorev suresi={summary.get("total_time_s")} s')
        for r in rows:
            mark = 'OK ' if r['correct'] and r['action_ok'] else 'YANLIS'
            log.info(f"  {mark} {r['object']:<6} gercek={r['true_label']:<9} "
                     f"({r['true_temperature']:6.1f} C) tahmin={r['predicted']:<9} "
                     f"islem={r['action']:<9} hissedilen={r['felt_estimate']}")
        log.info(f'CSV: {run_path}')
        log.info('=' * 64)
        if self.exit_on_done:
            self.create_timer(1.0, self._exit)

    def _exit(self):
        raise SystemExit(0)


def main(args=None):
    rclpy.init(args=args)
    node = ThermalEval()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


# ================================================================ ozet (CLI)
def summarize(argv=None):
    """Tum calistirmalari ozetler: calistirma tablosu, ortalama dogruluk/sure, karisiklik matrisi."""
    ap = argparse.ArgumentParser(description='Sicaklik deneyi sonuclarini ozetler')
    ap.add_argument('--dir', default=DEFAULT_DIR, help='sonuc klasoru')
    args, _ = ap.parse_known_args(argv)
    out_dir = os.path.realpath(os.path.expanduser(args.dir))
    summary_path = os.path.join(out_dir, 'summary.csv')
    if not os.path.exists(summary_path):
        print(f'Ozet dosyasi yok: {summary_path}')
        raise SystemExit(1)
    with open(summary_path, newline='', encoding='utf-8') as f:
        runs = list(csv.DictReader(f))

    print('| # | Senaryo | Dogru siniflandirma | Dogruluk | Dogru davranis | Gorev suresi (s) |')
    print('|---|---|---|---|---|---|')
    accs, times = [], []
    for i, r in enumerate(runs, 1):
        acc = float(r['accuracy'])
        accs.append(acc)
        if r['total_time_s']:
            times.append(float(r['total_time_s']))
        print(f"| {i} | {r['scene']} | {r['n_correct']} / {r['n_objects']} | "
              f"{acc * 100:.1f}% | {r.get('n_action_ok', '')} / {r['n_objects']} | "
              f"{r['total_time_s']} |")

    def mean_std(xs):
        if not xs:
            return math.nan, math.nan
        m = sum(xs) / len(xs)
        s = math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1)) if len(xs) > 1 else 0.0
        return m, s
    ma, sa = mean_std(accs)
    mt, st = mean_std(times)
    print(f'\nCalistirma sayisi: {len(runs)}')
    print(f'Ortalama dogruluk: {ma * 100:.1f}% (std {sa * 100:.1f})')
    print(f'Ortalama gorev suresi: {mt:.1f} s (std {st:.1f}) [simulasyon saati]')

    classes = list(LABELS) + ['unknown']
    conf = {t: {p: 0 for p in classes + ['missing']} for t in LABELS}
    dec_times = {lab: [] for lab in LABELS}
    for r in runs:
        path = os.path.join(out_dir, os.path.basename(r['run_file']))
        if not os.path.exists(path):
            continue
        with open(path, newline='', encoding='utf-8') as f:
            for row in csv.DictReader(f):
                t, p = row['true_label'], row['predicted']
                if t in conf:
                    conf[t][p if p in conf[t] else 'missing'] += 1
                    if row['decision_time_s']:
                        dec_times[t].append(float(row['decision_time_s']))
    print('\nKarisiklik matrisi (satir: gercek, sutun: tahmin)')
    print('| gercek \\ tahmin | ' + ' | '.join(classes) + ' |')
    print('|---' * (len(classes) + 1) + '|')
    for t in LABELS:
        print(f'| {t} | ' + ' | '.join(str(conf[t][p]) for p in classes) + ' |')
    print('\nSinif basina ortalama karar suresi (nesneye varistan karara, s):')
    for t in LABELS:
        m, s = mean_std(dec_times[t])
        print(f'  {t:<5}: {m:.2f} (std {s:.2f})')


# ================================================================ senaryo uretici (CLI)
def make_scene(argv=None):
    from ra4_control.kinematics import default_geometry_path, load_geometry
    from ra4_thermal.thermal_core import (DEFAULT_COUNTS, ThermalObject, generate_scene,
                                          load_gripper, plan_object_targets, save_scene)

    ap = argparse.ArgumentParser(description='Rastgele (seed ile tekrarlanabilir) senaryo uretir')
    ap.add_argument('--seed', type=int, required=True)
    ap.add_argument('--out', default=None, help='cikti yaml (varsayilan: '
                    f'{DEFAULT_DIR}/scenes/scene_seed<seed>.yaml)')
    for lab, default in DEFAULT_COUNTS.items():
        ap.add_argument(f'--{lab.replace("_", "-")}', type=int, default=default,
                        dest=lab, help=f'{lab} nesne sayisi (varsayilan {default})')
    args, _ = ap.parse_known_args(argv)
    counts = {lab: getattr(args, lab) for lab in DEFAULT_COUNTS}
    if any(not 0 <= v <= 4 for v in counts.values()):
        ap.error('kademe basina nesne sayisi 0..4 olmali')
    geom = load_geometry()
    grip = load_gripper(default_geometry_path())

    def reachable(x, y):
        try:
            plan_object_targets(ThermalObject('t', x, y, 0.025, 0.07, 0.0, 'warm'), geom, grip)
            return True
        except ValueError:
            return False
    scene = generate_scene(args.seed, counts, reachable=reachable)
    out = args.out or os.path.join(_safe_dir(os.path.join(DEFAULT_DIR, 'scenes')),
                                   f'scene_seed{args.seed}.yaml')
    save_scene(scene, os.path.expanduser(out))
    print(f'Senaryo yazildi: {os.path.expanduser(out)}')
    for o in scene.objects:
        print(f'  {o.name}: ({o.x:+.3f}, {o.y:+.3f})  {o.temperature:6.1f} C  {o.label}')


if __name__ == '__main__':
    main()
