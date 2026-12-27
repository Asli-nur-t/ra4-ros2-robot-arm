"""Sicaklik refleksi deneyi: birden cok yerlesimi (seed) art arda calistirir ve ozetler.

  ros2 run ra4_thermal thermal_experiments                  # seed 1..5
  ros2 run ra4_thermal thermal_experiments --seeds 1 2 3 4 5 6 7

Her calistirma ayri bir 'ros2 launch' surecidir (kendi surec grubunda). Bitince ya da zaman
asiminda butun grup kapatilir ve geride Gazebo sunucusu kalmadigindan emin olunur: aksi halde
sonraki calistirma eski dunyaya baglanip ("Another world of the same name is running") takilir.
Sonuclar ~/ra4_results/thermal/deney_<tarih>/ altina yazilir, sonda ozet basilir.
"""
from __future__ import annotations

import argparse
import datetime
import os
import signal
import subprocess
import time

from ra4_thermal.thermal_eval import DEFAULT_DIR, summarize

GZ_PATTERN = 'gz sim'


def _gz_running() -> bool:
    return subprocess.run(['pgrep', '-f', GZ_PATTERN], stdout=subprocess.DEVNULL,
                          check=False).returncode == 0


def cleanup_gazebo(timeout: float = 15.0) -> bool:
    """Kalan Gazebo sureclerini once nazikce, sonra zorla kapatir. Temizse True."""
    if not _gz_running():
        return True
    subprocess.run(['pkill', '-INT', '-f', GZ_PATTERN], check=False)
    t_end = time.monotonic() + timeout
    while time.monotonic() < t_end:
        if not _gz_running():
            return True
        time.sleep(0.5)
    subprocess.run(['pkill', '-KILL', '-f', GZ_PATTERN], check=False)
    time.sleep(1.0)
    return not _gz_running()


def _stop_group(proc: subprocess.Popen, grace: float = 20.0):
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if proc.poll() is not None:
            break
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            break
        try:
            proc.wait(timeout=grace if sig == signal.SIGINT else 5.0)
        except subprocess.TimeoutExpired:
            continue
    try:                                  # launch bitse de grupta kalan cocuklar
        os.killpg(proc.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def main(argv=None):
    ap = argparse.ArgumentParser(description='Sicaklik deneyini birden cok seed ile calistir')
    ap.add_argument('--seeds', type=int, nargs='+', default=[1, 2, 3, 4, 5])
    ap.add_argument('--timeout', type=float, default=900.0,
                    help='bir calistirma icin en uzun sure (s, duvar saati)')
    ap.add_argument('--out', default=None, help='sonuc klasoru')
    ap.add_argument('--visualizer', action='store_true', help='sicaklik panelini de ac')
    args = ap.parse_args(argv)
    if not 1 <= len(args.seeds) <= 50 or any(not 1 <= s <= 10**6 for s in args.seeds):
        ap.error('1..50 adet, 1..1000000 araliginda seed verin')
    if not 60.0 <= args.timeout <= 7200.0:
        ap.error('--timeout 60..7200 s olmali')
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    out = os.path.realpath(os.path.expanduser(args.out or os.path.join(DEFAULT_DIR,
                                                                      f'deney_{stamp}')))
    os.makedirs(out, exist_ok=True)
    print(f'Sonuc klasoru: {out}')
    failed = []
    for seed in args.seeds:
        if not cleanup_gazebo():
            raise SystemExit('Eski Gazebo surecleri kapatilamadi; "pkill -9 -f \'gz sim\'" deneyin')
        cmd = ['ros2', 'launch', 'ra4_thermal', 'thermal_demo.launch.py', f'seed:={seed}',
               'auto_exit:=true', f'output_dir:={out}',
               f'visualizer:={"true" if args.visualizer else "false"}']
        print(f'\n===== seed {seed} =====', flush=True)
        t0 = time.monotonic()
        proc = subprocess.Popen(cmd, start_new_session=True)
        try:
            code = proc.wait(timeout=args.timeout)
        except subprocess.TimeoutExpired:
            code = None
        except KeyboardInterrupt:
            _stop_group(proc)
            cleanup_gazebo()
            raise SystemExit('Kullanici durdurdu')
        _stop_group(proc)
        if code is None:
            failed.append(seed)
            print(f'seed {seed}: zaman asimi ({args.timeout:.0f} s), atlandi', flush=True)
        print(f'seed {seed}: {time.monotonic() - t0:.0f} s (duvar saati)', flush=True)
    cleanup_gazebo()
    if failed:
        print(f'\nTamamlanamayan seed(ler): {failed}')
    print()
    summarize(['--dir', out])
