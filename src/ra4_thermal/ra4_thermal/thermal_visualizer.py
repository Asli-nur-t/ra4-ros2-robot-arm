"""Sicaklik kontrol paneli: simulasyonla eszamanli, canli izleme ve kontrol penceresi.

Pencerede:
  - Avuc ici sensoru: buyuk, kademe rengine boyanmis anlik sicaklik (gecersizse "olcum yok"),
    Kalman tahmini, nesneye mesafe (TEMAS / mm / menzil disi), -20..100 C renk olcegi
  - Simulasyon kontrolu: Duraklat / Devam / Tek adim (Gazebo /world/<world>/control servisi),
    simulasyon saati ve gercek zaman orani (RTF)
  - Eklem acilari (q1..q4) ve kiskac cene acikligi
  - Ustten canli gorunum: robot kolunun izdusumu, sensorun algilama alani, nesneler (karar
    rengine boyanir; tutulan nesne tutucuyla birlikte hareket eder), birakma plakalari
  - Son 40 s'nin sicaklik-zaman grafigi (ham olcum + Kalman, kademe bantlari)
  - Nesne tablosu: hissedilen sicaklik, kademe, yapilan islem, sure

Tum gostergeler gelen ROS mesajlariyla 10 Hz'de guncellenir; zaman ekseni simulasyon saatidir.

Abone: /ra4/ee_temperature, /ra4/thermal/status, /ra4/thermal/result, /ra4/thermal/alert,
       /joint_states, /ra4/thermal/object_pose
Servis: /world/<world>/control (ros_gz_interfaces/srv/ControlWorld)
Kullanim: ros2 run ra4_thermal thermal_visualizer --ros-args -p scene_file:=<yaml>
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Temperature
from std_msgs.msg import String

from ra4_control.kinematics import (JOINT_NAMES, default_geometry_path, joint_positions,
                                    load_geometry, tool_point)
from ra4_thermal.object_poses import ObjectPoseTracker
from ra4_thermal.thermal_core import (DEFAULT_BOUNDARIES, LABELS, ZONES, SensorModel,
                                      load_gripper, load_scene, plain_level)

HISTORY_S = 40.0
T_MIN, T_MAX = -20.0, 100.0
CONTACT_MM = 6.0
GAP_S = 0.6                       # Kalman cizgisini bu sureden uzun bosluklarda kes
MAP_SIZE = 380                    # ustten gorunum (piksel)
MAP_SCALE = 300.0                 # piksel / metre
BG, PANEL, FG, MUTED = '#16181d', '#20232a', '#e8eaed', '#9aa0a6'
LEVEL_COLORS = {'very_cold': '#6a4cff', 'cold': '#3d8bfd', 'warm': '#2fb36b',
                'hot': '#f08c2e', 'very_hot': '#e5383b', 'unknown': '#8a8f98'}
ZONE_COLORS = {'cold': '#3d8bfd', 'warm': '#2fb36b', 'hot': '#f08c2e'}
MAX_MSG_BYTES = 16 * 1024
FINGER_JOINT = 'finger_left_joint'

# Panelde gosterilen Turkce metinler
LEVEL_UI = {'very_cold': 'ÇOK SOĞUK', 'cold': 'SOĞUK', 'warm': 'ILIK', 'hot': 'SICAK',
            'very_hot': 'ÇOK SICAK', 'unknown': 'ÖLÇÜM YOK'}
ACTION_UI = {'rejected': 'reddedildi (refleks)', 'no_reading': 'ölçüm yok, atlandı',
             'cold': 'SOĞUK bölgeye bırakıldı', 'warm': 'ILIK bölgeye bırakıldı',
             'hot': 'SICAK bölgeye bırakıldı', 'unreachable': 'ulaşılamıyor, atlandı'}
STATE_UI = {'GRASP': 'tutuluyor', 'TRANSPORT': 'taşınıyor → {} bölge',
            'PLACE': 'bırakılıyor → {} bölge', 'HOT_REFLEX': 'refleks: hızla geri çekiliyor',
            'COLD_REFLEX': 'refleks: geri çekiliyor, titreme', 'NO_READING': 'ölçüm yok'}
GESTURE_UI = {'open': 'açık', 'flinch': 'irkildi: ardına kadar açık',
              'clench': 'yumruk + takırdama', 'grip_cold': 'derin, sıkı, yavaş',
              'grip_warm': 'normal kavrama', 'grip_hot': 'tırnak ucuyla, hızlı',
              'release': 'yavaşça bırakıyor', 'shake': 'bıraktı, silkeliyor'}
_ALERT_WORDS = (('COK ', 'ÇOK '), ('SOGUK', 'SOĞUK'), ('bolgeye', 'bölgeye'),
                ('cekiliyor', 'çekiliyor'), ('Gorev', 'Görev'), ('sure', 'süre'),
                ('olcum', 'ölçüm'), ('algilama', 'algılama'), ('alaninda', 'alanında'),
                ('gecerli', 'geçerli'), ('tamamlandi', 'tamamlandı'), (' C ', ' °C '))


def alert_tr(text: str) -> str:
    """Karar node'unun ASCII uyari metnini panelde Turkce karakterlerle gosterir."""
    for a, b in _ALERT_WORDS:
        text = text.replace(a, b)
    return text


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
        world = str(self.declare_parameter('world_name', 'ra4_world').value)
        if not world.replace('_', '').isalnum():
            raise ValueError('world_name yalnizca harf, rakam ve _ icermeli')
        scene = load_scene(scene_file)
        self.scene_name = scene.name
        self.order = [o.name for o in sorted(scene.objects, key=lambda o: math.atan2(o.y, o.x))]
        self.tracker = ObjectPoseTracker(scene.objects)
        self.range = float(self.declare_parameter('detection_range', 0.12).value)
        self.geom = load_geometry()
        self.grip = load_gripper(default_geometry_path())
        self.lock = threading.Lock()
        self.raw = deque()            # (t, deger)
        self.est = deque()            # (t, kalman)
        self.last_value = math.nan
        self.status: dict = {}
        self.results: dict = {}
        self.alerts = deque(maxlen=4)
        self.q = None
        self.finger = None            # sol cene eklem acisi (rad)
        self.control_msg = ''
        self.commanded_pause = None   # (duraklat mi, duvar saati) son basarili komut
        self._control = None
        try:
            from ros_gz_interfaces.srv import ControlWorld
            self._ControlWorld = ControlWorld
            self._control = self.create_client(ControlWorld, f'/world/{world}/control')
        except ImportError:
            self._ControlWorld = None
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
            if FINGER_JOINT in index:
                self.finger = float(msg.position[index[FINGER_JOINT]])

    # ------------------------------------------------------------ hesaplar
    def sensor_xyz(self):
        if self.q is None:
            return None
        return tool_point(self.q, self.geom, self.grip.palm_length)

    def nearest_distance(self):
        p = self.sensor_xyz()
        if p is None:
            return None
        _, d = SensorModel().nearest(p, self.tracker.objects)
        return d

    def finger_gap_mm(self):
        if self.finger is None:
            return None
        return 2.0 * max(self.grip.inner_half_gap(self.finger), 0.0) * 1000.0

    # ------------------------------------------------------------ simulasyon kontrolu
    def control_available(self) -> bool:
        return self._control is not None and self._control.service_is_ready()

    def world_control(self, pause=None, step_iterations=0):
        """Gazebo'yu duraklat/devam ettir ya da duraklatilmisken N adim ilerlet."""
        if not self.control_available():
            self.control_msg = 'kontrol servisi yok'
            return
        req = self._ControlWorld.Request()
        if pause is not None:
            req.world_control.pause = bool(pause)
        if step_iterations > 0:
            req.world_control.pause = True
            req.world_control.multi_step = int(step_iterations)
        fut = self._control.call_async(req)
        fut.add_done_callback(lambda f: self._on_control(f, req.world_control.pause))

    def _on_control(self, fut, pause):
        res = fut.result()
        if res is not None and res.success:
            self.control_msg = ''
            self.commanded_pause = (bool(pause), time.monotonic())
        else:
            self.control_msg = 'komut reddedildi'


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
        self.root.title(f'RA4 – Sıcaklık Kontrol Paneli ({node.scene_name})')
        self.root.configure(bg=BG)
        self.root.geometry('1280x880')
        self.root.minsize(1100, 700)
        self.paused = False
        self._clock = deque(maxlen=40)       # (duvar saati, sim saati)

        left = tk.Frame(self.root, bg=PANEL, padx=14, pady=10)
        left.grid(row=0, column=0, sticky='nsew', padx=(10, 5), pady=10)
        mid = tk.Frame(self.root, bg=PANEL, padx=6, pady=6)
        mid.grid(row=0, column=1, sticky='nsew', padx=5, pady=10)
        right = tk.Frame(self.root, bg=PANEL, padx=6, pady=6)
        right.grid(row=0, column=2, sticky='nsew', padx=(5, 10), pady=10)
        bottom = tk.Frame(self.root, bg=PANEL, padx=8, pady=8)
        bottom.grid(row=1, column=0, columnspan=3, sticky='nsew', padx=10, pady=(0, 10))
        self.root.columnconfigure(2, weight=1)
        self.root.rowconfigure(1, weight=1)

        # ---- sol: sensor + kontrol + eklemler
        tk.Label(left, text='Avuç içi sıcaklık sensörü', bg=PANEL, fg=MUTED,
                 font=('DejaVu Sans', 11)).pack(anchor='w')
        self.big = tk.Label(left, text='--', bg=PANEL, fg=FG, font=('DejaVu Sans', 40, 'bold'))
        self.big.pack(anchor='w')
        self.badge = tk.Label(left, text='ÖLÇÜM YOK', bg=LEVEL_COLORS['unknown'], fg='white',
                              font=('DejaVu Sans', 12, 'bold'), padx=10, pady=2)
        self.badge.pack(anchor='w', pady=(0, 6))
        self.scale = tk.Canvas(left, width=290, height=52, bg=PANEL, highlightthickness=0)
        self.scale.pack(anchor='w')
        self._draw_scale_background()
        self.info = {}
        for key, title in (('kalman', 'Kalman tahmini'), ('dist', 'Nesneye mesafe'),
                           ('state', 'Durum'), ('held', 'Tutulan nesne'),
                           ('progress', 'İlerleme')):
            self.info[key] = self._row(left, title)

        tk.Label(left, text='Simülasyon', bg=PANEL, fg=MUTED,
                 font=('DejaVu Sans', 11)).pack(anchor='w', pady=(10, 2))
        btns = tk.Frame(left, bg=PANEL)
        btns.pack(anchor='w')
        bstyle = dict(bg='#2b2f38', fg=FG, activebackground='#3a3f4b', activeforeground=FG,
                      relief='flat', font=('DejaVu Sans', 10, 'bold'), padx=10, pady=3)
        self.btn_pause = tk.Button(btns, text='⏸ Duraklat', command=self.toggle_pause, **bstyle)
        self.btn_pause.pack(side='left')
        self.btn_step = tk.Button(btns, text='⏭ 0.1 s', command=self.step, **bstyle)
        self.btn_step.pack(side='left', padx=6)
        for key, title in (('sim', 'Sim. saati'), ('rtf', 'Gerçek zaman oranı'),
                           ('ctrl', 'Durum')):
            self.info[key] = self._row(left, title)

        tk.Label(left, text='Eklemler', bg=PANEL, fg=MUTED,
                 font=('DejaVu Sans', 11)).pack(anchor='w', pady=(10, 2))
        for i in range(4):
            self.info[f'q{i + 1}'] = self._row(left, f'q{i + 1} ({JOINT_NAMES[i]})')
        self.info['gap'] = self._row(left, 'Çene açıklığı')
        self.info['gesture'] = self._row(left, 'Kıskaç')

        # ---- orta: ustten canli gorunum
        tk.Label(mid, text='Üstten canlı görünüm', bg=PANEL, fg=MUTED,
                 font=('DejaVu Sans', 11)).pack(anchor='w')
        self.map = tk.Canvas(mid, width=MAP_SIZE, height=MAP_SIZE, bg='#1b1e24',
                             highlightthickness=0)
        self.map.pack()
        self._draw_map_background()
        self.map_dyn = []

        # ---- sag: grafik
        self.fig = Figure(figsize=(5.0, 3.9), dpi=100, facecolor=PANEL)
        self.ax = self.fig.add_subplot(111)
        self.canvas = FigureCanvasTkAgg(self.fig, master=right)
        self.canvas.get_tk_widget().pack(fill='both', expand=True)
        self._setup_axes()

        # ---- alt: tablo + son uyari
        style = ttk.Style(self.root)
        style.theme_use('clam')
        style.configure('Treeview', background=PANEL, fieldbackground=PANEL, foreground=FG,
                        rowheight=21, font=('DejaVu Sans', 10))
        style.configure('Treeview.Heading', background='#2b2f38', foreground=FG,
                        font=('DejaVu Sans', 10, 'bold'))
        cols = ('obj', 'felt', 'level', 'action', 'time')
        self.table = ttk.Treeview(bottom, columns=cols, show='headings', height=8)
        for c, title, w in zip(cols, ('Nesne', 'Hissedilen (°C)', 'Kademe', 'İşlem', 'Süre (s)'),
                               (90, 120, 120, 320, 90)):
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

    def _row(self, parent, title):
        row = self.tk.Frame(parent, bg=PANEL)
        row.pack(fill='x', pady=1)
        self.tk.Label(row, text=title, bg=PANEL, fg=MUTED, width=18, anchor='w',
                      font=('DejaVu Sans', 9)).pack(side='left')
        lbl = self.tk.Label(row, text='-', bg=PANEL, fg=FG, anchor='w',
                            font=('DejaVu Sans', 9, 'bold'))
        lbl.pack(side='left')
        return lbl

    # ------------------------------------------------------------ kontrol
    def toggle_pause(self):
        self.node.world_control(pause=not self.paused)

    def step(self):
        self.node.world_control(step_iterations=100)     # 100 x 1 ms = 0.1 s

    # ------------------------------------------------------------ olcek ve grafik
    def _x(self, t):
        return 10 + (min(max(t, T_MIN), T_MAX) - T_MIN) / (T_MAX - T_MIN) * 270

    def _draw_scale_background(self):
        c = self.scale
        edges = [T_MIN, *DEFAULT_BOUNDARIES, T_MAX]
        for lab, lo, hi in zip(LABELS, edges, edges[1:]):
            c.create_rectangle(self._x(lo), 18, self._x(hi), 32, fill=LEVEL_COLORS[lab], width=0)
        for b in (T_MIN, *DEFAULT_BOUNDARIES):
            c.create_text(self._x(b), 42, text=f'{b:g}', fill=MUTED, font=('DejaVu Sans', 8))
        c.create_text(self._x(T_MAX) - 10, 42, text=f'{T_MAX:g} °C', fill=MUTED,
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

    # ------------------------------------------------------------ ustten gorunum
    def _w2c(self, x, y):
        """Dunya (x ileri, y sol) -> tuval: robotun onu yukari bakar."""
        c = MAP_SIZE / 2
        return c - y * MAP_SCALE, c - x * MAP_SCALE

    def _draw_map_background(self):
        m = self.map
        cx, cy = self._w2c(0, 0)
        for r in (0.34, 0.50):
            rr = r * MAP_SCALE
            m.create_oval(cx - rr, cy - rr, cx + rr, cy + rr, outline='#2c313a', dash=(3, 4))
        m.create_text(cx, 12, text='ön (+x)', fill=MUTED, font=('DejaVu Sans', 8))
        for label, z in ZONES.items():
            a = math.radians(z.azimuth_deg)
            ux, uy = math.cos(a), math.sin(a)          # radyal
            tx, ty = -math.sin(a), math.cos(a)         # teget
            zx, zy = z.center
            hr, ht = z.size_radial / 2, z.size_tangential / 2
            pts = []
            for sr, st in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                pts += self._w2c(zx + sr * hr * ux + st * ht * tx, zy + sr * hr * uy + st * ht * ty)
            m.create_polygon(*pts, fill=ZONE_COLORS[label], stipple='gray50', outline='')
            lx, ly = self._w2c(zx * 1.45, zy * 1.45)
            m.create_text(lx, ly, text=LEVEL_UI[label], fill=ZONE_COLORS[label],
                          font=('DejaVu Sans', 8, 'bold'))
        r = 0.10 * MAP_SCALE
        m.create_oval(cx - r, cy - r, cx + r, cy + r, fill='#2b2f38', outline='#4a505c')

    def _draw_map(self, status, results, valid):
        m, n = self.map, self.node
        for item in self.map_dyn:
            m.delete(item)
        self.map_dyn = []
        add = self.map_dyn.append
        if n.q is not None:
            pts = [(0.0, 0.0)] + [(p[0], p[1]) for p in joint_positions(n.q, n.geom)[1:]]
            flat = [c for x, y in pts for c in self._w2c(x, y)]
            add(m.create_line(*flat, fill='#5fb3b3', width=5, capstyle='round'))
        active = status.get('object')
        held = status.get('held')
        for o in n.tracker.objects:
            r = results.get(o.name)
            if r:
                color = LEVEL_COLORS.get(r.get('predicted'), LEVEL_COLORS['unknown'])
            elif o.name == active and status.get('decided'):
                color = LEVEL_COLORS.get(status['decided'], '#c9c9c9')
            else:
                color = '#9aa0a6'
            x, y = self._w2c(o.x, o.y)
            rad = max(o.radius * MAP_SCALE, 7)
            outline = '#ffd166' if o.name in (active, held) else '#1b1e24'
            add(m.create_oval(x - rad, y - rad, x + rad, y + rad, fill=color, outline=outline,
                              width=3 if o.name in (active, held) else 1))
            add(m.create_text(x, y - rad - 7, text=o.name.replace('obj_', ''), fill=FG,
                              font=('DejaVu Sans', 8)))
        p = n.sensor_xyz()
        if p is not None:
            x, y = self._w2c(p[0], p[1])
            rr = n.range * MAP_SCALE
            add(m.create_oval(x - rr, y - rr, x + rr, y + rr,
                              outline='#ffd166' if valid else '#5c6370', dash=(4, 3), width=2))
            add(m.create_line(x - 8, y, x + 8, y, fill='#ffd166', width=2))
            add(m.create_line(x, y - 8, x, y + 8, fill='#ffd166', width=2))

    # ------------------------------------------------------------ dongu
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
        t_sim = n.now()

        # simulasyon saati, RTF ve duraklama tespiti
        wall = time.monotonic()
        self._clock.append((wall, t_sim))
        w0, s0 = self._clock[0]
        rtf = (t_sim - s0) / (wall - w0) if wall - w0 > 0.5 else None
        # Panelden verilen son komut 3 s icindeyse onu esas al; degilse saatin akisina bak
        # (Gazebo arayuzunden duraklatma da boylece gorunur).
        cmd = n.commanded_pause
        if cmd is not None and wall - cmd[1] < 3.0:
            self.paused = cmd[0]
        else:
            self.paused = rtf is not None and rtf < 0.02 and len(self._clock) >= 20
        self.info['sim'].config(text=f'{t_sim:7.1f} s')
        self.info['rtf'].config(text='-' if rtf is None else f'{rtf * 100:.0f} %')
        ctrl = n.control_msg or ('DURAKLATILDI' if self.paused else 'çalışıyor')
        self.info['ctrl'].config(text=ctrl, fg='#ffd166' if self.paused else FG)
        self.btn_pause.config(text='▶ Devam' if self.paused else '⏸ Duraklat')
        state = 'normal' if n.control_available() else 'disabled'
        self.btn_pause.config(state=state)
        self.btn_step.config(state=state if self.paused else 'disabled')

        valid = isinstance(value, float) and math.isfinite(value)
        if valid:
            lab = LABELS[plain_level(value)]
            self.big.config(text=f'{value:5.1f} °C', fg=LEVEL_COLORS[lab])
            self.badge.config(text=LEVEL_UI[lab], bg=LEVEL_COLORS[lab])
            x = self._x(value)
            self.scale.coords(self.pointer, x - 6, 4, x + 6, 4, x, 16)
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
        st = status.get('state', '-')
        obj = status.get('object')
        self.info['state'].config(text=f'{st}' + (f'  ({obj})' if obj else ''))
        self.info['held'].config(text=status.get('held') or '-')
        self.info['progress'].config(text=f"{status.get('done', 0)} / {status.get('total', '-')}")
        if n.q is not None:
            for i in range(4):
                self.info[f'q{i + 1}'].config(text=f'{math.degrees(n.q[i]):7.1f}°')
        gap = n.finger_gap_mm()
        self.info['gap'].config(text='-' if gap is None else f'{gap:.0f} mm')
        self.info['gesture'].config(text=GESTURE_UI.get(status.get('gesture'), '-'))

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
                            STATE_UI.get(st, st).format(LEVEL_UI.get(decided, '')), '-')
                else:
                    lvl = status.get('level')
                    vals = (name, '-' if est_v is None else f'{est_v:.1f}',
                            LEVEL_UI.get(lvl, '-') if lvl else '-', 'yaklaşılıyor / ölçülüyor', '-')
                tags.append('active')
            else:
                continue
            self.table.item(name, values=vals, tags=tags)
        self.alert.config(text=alert_tr(alerts[-1]) if alerts else '')
        self._draw_map(status, results, valid)

        self._plot_tick += 1
        if self._plot_tick % 2 == 0:
            if raw:
                self.raw_line.set_data([t for t, _ in raw], [v for _, v in raw])
            if est:
                self.est_line.set_data(*with_gaps(est))
            self.ax.set_xlim(t_sim - HISTORY_S, t_sim + 0.5)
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
