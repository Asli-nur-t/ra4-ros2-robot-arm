"""Sicaklik paneli: avuc ici sensorunun anlik degeri, kademesi, grafigi ve nesne tablosu.

Pencerede:
  - Buyuk, kademe rengine boyanmis anlik sicaklik (gecersizse "olcum yok")
  - Kalman tahmini, sensorun en yakin nesneye mesafesi (TEMAS / mm / menzil disi),
    karar node'unun durumu ve tutulan nesne
  - -20..100 C renk olcegi: kademe sinirlari ve anlik degerin isareti
  - Son 40 s'nin sicaklik-zaman grafigi: ham olcumler (nokta), Kalman tahmini (cizgi),
    kademe bantlari
  - Nesne tablosu: hissedilen sicaklik, kademe, yapilan islem, sure

Abone: /ra4/ee_temperature, /ra4/thermal/status, /ra4/thermal/result, /ra4/thermal/alert,
       /joint_states, /ra4/thermal/object_pose
Kullanim: ros2 run ra4_thermal thermal_visualizer --ros-args -p scene_file:=<yaml>
"""
from __future__ import annotations

import json
import math
import os
import threading
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Temperature
from std_msgs.msg import String

from ra4_control.kinematics import (JOINT_NAMES, default_geometry_path, load_geometry,
                                    tool_point)
from ra4_thermal.object_poses import ObjectPoseTracker
from ra4_thermal.thermal_core import (DEFAULT_BOUNDARIES, LABELS, SensorModel, load_gripper,
                                      load_scene, plain_level)

HISTORY_S = 40.0
T_MIN, T_MAX = -20.0, 100.0
CONTACT_MM = 6.0
BG, PANEL, FG, MUTED = '#16181d', '#20232a', '#e8eaed', '#9aa0a6'
LEVEL_COLORS = {'very_cold': '#6a4cff', 'cold': '#3d8bfd', 'warm': '#2fb36b',
                'hot': '#f08c2e', 'very_hot': '#e5383b', 'unknown': '#8a8f98'}
MAX_MSG_BYTES = 16 * 1024
GAP_S = 0.6       # Kalman cizgisini bu sureden uzun bosluklarda kes
# Panelde gosterilen Turkce metinler
LEVEL_UI = {'very_cold': 'ÇOK SOĞUK', 'cold': 'SOĞUK', 'warm': 'ILIK', 'hot': 'SICAK',
            'very_hot': 'ÇOK SICAK', 'unknown': 'ÖLÇÜM YOK'}
ACTION_UI = {'rejected': 'reddedildi (refleks)', 'no_reading': 'ölçüm yok, atlandı',
             'cold': 'SOĞUK bölgeye bırakıldı', 'warm': 'ILIK bölgeye bırakıldı',
             'hot': 'SICAK bölgeye bırakıldı', 'unreachable': 'ulaşılamıyor, atlandı'}


_ALERT_WORDS = (('COK ', 'ÇOK '), ('SOGUK', 'SOĞUK'), ('bolgeye', 'bölgeye'),
                ('cekiliyor', 'çekiliyor'), ('Gorev', 'Görev'), ('sure', 'süre'),
                ('olcum', 'ölçüm'), ('algilama', 'algılama'), ('alaninda', 'alanında'),
                ('gecerli', 'geçerli'), ('tamamlandi', 'tamamlandı'), (' C ', ' °C '))


def alert_tr(text: str) -> str:
    """Karar node'unun ASCII uyari metnini panelde Turkce karakterlerle gosterir."""
    for a, b in _ALERT_WORDS:
        text = text.replace(a, b)
    return text


STATE_UI = {'GRASP': 'tutuluyor', 'TRANSPORT': 'taşınıyor → {} bölge',
            'PLACE': 'bırakılıyor → {} bölge', 'HOT_REFLEX': 'refleks: hızla geri çekiliyor',
            'COLD_REFLEX': 'refleks: geri çekiliyor, titreme', 'NO_READING': 'ölçüm yok'}


def with_gaps(points, gap=GAP_S):
    """(t, v) listesini cizim icin x, y dizilerine cevirir; uzun bosluklara NaN koyar."""
    xs, ys, last = [], [], None
    for t, v in points:
        if last is not None and t - last > gap:
            xs.append(math.nan)
            ys.append(math.nan)
        xs.append(t)
        ys.append(v)
        last = t
    return xs, ys


class PanelNode(Node):
    """ROS tarafi: gelen verileri kilit altinda paylasilan yapilara yazar."""

    def __init__(self):
        super().__init__('thermal_visualizer', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        scene_file = str(self.declare_parameter('scene_file', '').value)
        if not scene_file:
            raise ValueError('scene_file parametresi gerekli')
        scene = load_scene(scene_file)
        self.scene_name = scene.name
        self.order = [o.name for o in sorted(scene.objects, key=lambda o: math.atan2(o.y, o.x))]
        self.tracker = ObjectPoseTracker(scene.objects)
        self.range = float(self.declare_parameter('detection_range', 0.12).value)
        self.geom = load_geometry()
        self.sensor_offset = load_gripper(default_geometry_path()).palm_length
        self.lock = threading.Lock()
        self.raw = deque()            # (t, deger)
        self.est = deque()            # (t, kalman)
        self.last_value = math.nan
        self.status: dict = {}
        self.results: dict = {}
        self.alerts = deque(maxlen=4)
        self.q = None
        self.create_subscription(Temperature, '/ra4/ee_temperature', self._on_temp, 20)
        self.create_subscription(String, '/ra4/thermal/status', self._on_status, 10)
        self.create_subscription(String, '/ra4/thermal/result', self._on_result, 20)
        self.create_subscription(String, '/ra4/thermal/alert', self._on_alert, 20)
        self.create_subscription(String, '/ra4/thermal/object_pose',
                                 lambda m: self.tracker.update_from_json(m.data), 50)
        self.create_subscription(JointState, '/joint_states', self._on_js, qos_profile_sensor_data)

    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _trim(self, dq, t):
        while dq and dq[0][0] < t - HISTORY_S:
            dq.popleft()

    def _on_temp(self, msg: Temperature):
        t = self.now()
        with self.lock:
            self.last_value = msg.temperature
            if math.isfinite(msg.temperature):
                self.raw.append((t, msg.temperature))
            self._trim(self.raw, t)

    def _json(self, msg):
        if len(msg.data) > MAX_MSG_BYTES:
            return None
        try:
            d = json.loads(msg.data)
        except json.JSONDecodeError:
            return None
        return d if isinstance(d, dict) else None

    def _on_status(self, msg: String):
        d = self._json(msg)
        if d is None:
            return
        t = self.now()
        with self.lock:
            self.status = d
            est = d.get('estimate')
            if isinstance(est, (int, float)) and math.isfinite(est):
                self.est.append((t, float(est)))
            self._trim(self.est, t)

    def _on_result(self, msg: String):
        d = self._json(msg)
        if d and d.get('type') == 'object' and d.get('scene') == self.scene_name:
            with self.lock:
                self.results[str(d.get('object'))] = d

    def _on_alert(self, msg: String):
        with self.lock:
            self.alerts.append(msg.data[:200])

    def _on_js(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        if all(n in index for n in JOINT_NAMES) and len(msg.position) >= len(msg.name):
            self.q = np.array([msg.position[index[n]] for n in JOINT_NAMES])

    def nearest_distance(self):
        if self.q is None:
            return None
        p = tool_point(self.q, self.geom, self.sensor_offset)
        _, d = SensorModel().nearest(p, self.tracker.objects)
        return d


class ThermalPanel:
    """Tk arayuzu (ana is parcacigi)."""

    def __init__(self, node: PanelNode):
        import tkinter as tk
        from tkinter import ttk
        import matplotlib
        matplotlib.use('TkAgg')
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        self.tk, self.node = tk, node
        self.root = tk.Tk()
        self.root.title(f'RA4 – Sıcaklık Paneli ({node.scene_name})')
        self.root.configure(bg=BG)
        self.root.geometry('980x640')

        left = tk.Frame(self.root, bg=PANEL, padx=16, pady=12)
        left.grid(row=0, column=0, sticky='nsew', padx=(10, 5), pady=10)
        right = tk.Frame(self.root, bg=PANEL, padx=8, pady=8)
        right.grid(row=0, column=1, sticky='nsew', padx=(5, 10), pady=10)
        bottom = tk.Frame(self.root, bg=PANEL, padx=8, pady=8)
        bottom.grid(row=1, column=0, columnspan=2, sticky='nsew', padx=10, pady=(0, 10))
        self.root.columnconfigure(1, weight=1)
        self.root.rowconfigure(1, weight=1)

        tk.Label(left, text='Avuç içi sıcaklık sensörü', bg=PANEL, fg=MUTED,
                 font=('DejaVu Sans', 11)).pack(anchor='w')
        self.big = tk.Label(left, text='--', bg=PANEL, fg=FG, font=('DejaVu Sans', 46, 'bold'))
        self.big.pack(anchor='w', pady=(4, 0))
        self.badge = tk.Label(left, text='ÖLÇÜM YOK', bg=LEVEL_COLORS['unknown'], fg='white',
                              font=('DejaVu Sans', 12, 'bold'), padx=10, pady=2)
        self.badge.pack(anchor='w', pady=(2, 10))
        self.info = {}
        for key, title in (('kalman', 'Kalman tahmini'), ('dist', 'Nesneye mesafe'),
                           ('state', 'Durum'), ('held', 'Tutulan nesne'),
                           ('progress', 'İlerleme')):
            row = tk.Frame(left, bg=PANEL)
            row.pack(fill='x', pady=1)
            tk.Label(row, text=title, bg=PANEL, fg=MUTED, width=15, anchor='w',
                     font=('DejaVu Sans', 10)).pack(side='left')
            lbl = tk.Label(row, text='-', bg=PANEL, fg=FG, anchor='w',
                           font=('DejaVu Sans', 10, 'bold'))
            lbl.pack(side='left')
            self.info[key] = lbl
        self.scale = tk.Canvas(left, width=300, height=58, bg=PANEL, highlightthickness=0)
        self.scale.pack(anchor='w', pady=(12, 0))
        self._draw_scale_background()

        self.fig = Figure(figsize=(5.6, 3.2), dpi=100, facecolor=PANEL)
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill='both', expand=True)
        self._setup_axes()

        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('Treeview', background=PANEL, fieldbackground=PANEL, foreground=FG,
                        rowheight=22, font=('DejaVu Sans', 10))
        style.configure('Treeview.Heading', background='#2b2f38', foreground=FG,
                        font=('DejaVu Sans', 10, 'bold'))
        cols = ('obj', 'felt', 'level', 'action', 'time')
        self.table = ttk.Treeview(bottom, columns=cols, show='headings', height=8)
        for c, title, w in zip(cols, ('Nesne', 'Hissedilen (°C)', 'Kademe', 'İşlem', 'Süre (s)'),
                               (90, 120, 120, 300, 90)):
            self.table.heading(c, text=title)
            self.table.column(c, width=w, anchor='w')
        for lab, color in LEVEL_COLORS.items():
            self.table.tag_configure(lab, foreground=color)
        self.table.tag_configure('active', background='#3a3420')
        for name in node.order:
            self.table.insert('', 'end', iid=name, values=(name, '-', '-', 'bekliyor', '-'))
        self.table.pack(fill='both', expand=True)
        self.alert = tk.Label(bottom, text='', bg=PANEL, fg='#ffd166', anchor='w',
                              font=('DejaVu Sans', 10))
        self.alert.pack(fill='x', pady=(6, 0))
        self._plot_tick = 0
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.closed = False

    # ------------------------------------------------------------ cizim
    def _x(self, t):
        return 10 + (min(max(t, T_MIN), T_MAX) - T_MIN) / (T_MAX - T_MIN) * 280

    def _draw_scale_background(self):
        c = self.scale
        edges = [T_MIN, *DEFAULT_BOUNDARIES, T_MAX]
        for lab, lo, hi in zip(LABELS, edges, edges[1:]):
            c.create_rectangle(self._x(lo), 22, self._x(hi), 36, fill=LEVEL_COLORS[lab], width=0)
        for b in DEFAULT_BOUNDARIES:
            c.create_text(self._x(b), 46, text=f'{b:g}', fill=MUTED, font=('DejaVu Sans', 8))
        c.create_text(self._x(T_MIN), 46, text=f'{T_MIN:g}', fill=MUTED, font=('DejaVu Sans', 8))
        c.create_text(self._x(T_MAX) - 8, 46, text=f'{T_MAX:g} °C', fill=MUTED,
                      font=('DejaVu Sans', 8))
        self.pointer = c.create_polygon(0, 0, 0, 0, 0, 0, fill=FG)

    def _setup_axes(self):
        ax = self.ax
        ax.set_facecolor(PANEL)
        edges = [T_MIN, *DEFAULT_BOUNDARIES, T_MAX]
        for lab, lo, hi in zip(LABELS, edges, edges[1:]):
            ax.axhspan(lo, hi, color=LEVEL_COLORS[lab], alpha=0.10, lw=0)
        for b in DEFAULT_BOUNDARIES:
            ax.axhline(b, color=MUTED, lw=0.6, ls='--')
        self.raw_line, = ax.plot([], [], '.', ms=3, color='#c9d1d9', alpha=0.6, label='ham ölçüm')
        self.est_line, = ax.plot([], [], '-', lw=2.0, color='#ffd166', label='Kalman tahmini')
        ax.set_ylim(T_MIN, T_MAX)
        ax.set_xlabel('süre (s, simülasyon)', color=MUTED, fontsize=9)
        ax.set_ylabel('sıcaklık (°C)', color=MUTED, fontsize=9)
        ax.tick_params(colors=MUTED, labelsize=8)
        for s in ax.spines.values():
            s.set_color('#3a3f4b')
        ax.legend(loc='upper left', fontsize=8, facecolor=PANEL, edgecolor='#3a3f4b',
                  labelcolor=FG)
        self.fig.tight_layout()

    def refresh(self):
        if self.closed:
            return
        n = self.node
        with n.lock:
            value = n.last_value
            raw = list(n.raw)
            est = list(n.est)
            status = dict(n.status)
            results = dict(n.results)
            alerts = list(n.alerts)
        dist = n.nearest_distance()

        valid = isinstance(value, float) and math.isfinite(value)
        if valid:
            lab = LABELS[plain_level(value)]
            self.big.config(text=f'{value:5.1f} °C', fg=LEVEL_COLORS[lab])
            self.badge.config(text=LEVEL_UI[lab], bg=LEVEL_COLORS[lab])
            x = self._x(value)
            self.scale.coords(self.pointer, x - 6, 8, x + 6, 8, x, 20)
        else:
            self.big.config(text='-- °C', fg=MUTED)
            self.badge.config(text='ÖLÇÜM YOK (menzil dışı)', bg=LEVEL_COLORS['unknown'])
            self.scale.coords(self.pointer, 0, 0, 0, 0, 0, 0)
        est_v = status.get('estimate')
        self.info['kalman'].config(text='-' if est_v is None else f'{est_v:.1f} °C')
        if dist is None:
            self.info['dist'].config(text='-')
        elif dist * 1000 <= CONTACT_MM:
            self.info['dist'].config(text='TEMAS', fg='#ffd166')
        elif dist <= n.range:
            self.info['dist'].config(text=f'{dist * 1000:.0f} mm', fg=FG)
        else:
            self.info['dist'].config(text='menzil dışı', fg=MUTED)
        state = status.get('state', '-')
        obj = status.get('object')
        self.info['state'].config(text=f'{state}' + (f'  ({obj})' if obj else ''))
        self.info['held'].config(text=status.get('held') or '-')
        self.info['progress'].config(text=f"{status.get('done', 0)} / {status.get('total', '-')}")

        for name in n.order:
            r = results.get(name)
            tags = []
            if r:
                pred = r.get('predicted', 'unknown')
                felt = r.get('felt_estimate')
                t0, t1 = r.get('t_start'), r.get('t_end')
                vals = (name, '-' if felt is None else f'{felt:.1f}', LEVEL_UI.get(pred, pred),
                        ACTION_UI.get(r.get('action', ''), r.get('action', '')),
                        '-' if t0 is None or t1 is None else f'{t1 - t0:.1f}')
                tags.append(pred if pred in LEVEL_COLORS else 'unknown')
            elif name == obj:
                decided = status.get('decided')
                if decided:
                    felt = status.get('felt')
                    vals = (name, '-' if felt is None else f'{felt:.1f}', LEVEL_UI.get(decided, '-'),
                            STATE_UI.get(state, state).format(LEVEL_UI.get(decided, '')), '-')
                else:
                    lvl = status.get('level')
                    vals = (name, '-' if est_v is None else f'{est_v:.1f}',
                            LEVEL_UI.get(lvl, '-') if lvl else '-', 'yaklaşılıyor / ölçülüyor', '-')
                tags.append('active')
            else:
                continue
            self.table.item(name, values=vals, tags=tags)
        self.alert.config(text=alert_tr(alerts[-1]) if alerts else '')

        self._plot_tick += 1
        if self._plot_tick % 2 == 0:
            t_now = n.now()
            if raw:
                self.raw_line.set_data([t for t, _ in raw], [v for _, v in raw])
            if est:
                self.est_line.set_data(*with_gaps(est))
            self.ax.set_xlim(t_now - HISTORY_S, t_now + 0.5)
            self.canvas.draw_idle()
        self.root.after(100, self.refresh)

    def close(self):
        self.closed = True
        self.root.quit()

    def run(self):
        self.root.after(200, self.refresh)
        self.root.mainloop()


def main(args=None):
    if not os.environ.get('DISPLAY') and not os.environ.get('WAYLAND_DISPLAY'):
        raise SystemExit('Grafik ekran bulunamadi (DISPLAY tanimli degil).')
    rclpy.init(args=args)
    node = PanelNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        ThermalPanel(node).run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
