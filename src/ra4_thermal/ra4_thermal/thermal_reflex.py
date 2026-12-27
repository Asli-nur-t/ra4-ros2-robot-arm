"""Karar mekanizmasi: sicaklik olcumunu isleyip tutucu kolun davranisini secen durum makinesi.

Durumlar (durum diyagrami README'de):
  WAIT_SYSTEM -> HOME -> SELECT -> APPROACH -> PROBE --+--> HOT_REFLEX  (cok sicak)  --> SELECT
                                                       +--> COLD_REFLEX (cok soguk)  --> SELECT
                                                       +--> GRASP -> TRANSPORT -> PLACE --> SELECT
                                                       +--> NO_READING              --> SELECT
  SELECT (nesne kalmadi) -> DONE

Davranislar (gozle ayirt edilebilir):
  COK SICAK  : parmaklar acik, cok hizli (0.6 s) yukari-geri cekilme, nesne yerinde birakilir
  COK SOGUK  : daha yavas geri cekilme + bilekte 3 kez titreme, nesne yerinde birakilir
  SOGUK/ILIK/SICAK : parmaklar kapanir, nesne kaldirilip kendi bolgesindeki plakaya birakilir
  OLCUM YOK  : olcum yuksekliginde gecerli olcum gelmezse nesne atlanir

Gurultuye dayaniklilik: Kalman filtresi + kademe sinirlarinda histerezis + onay sayaci
(thermal_core.ProbeMonitor). Cok sicak/cok soguk refleksi inis sirasinda, onaylandigi anda
tetiklenir (insan gibi: dokunmadan once el cekilir). Diger kademelerin karari olcum
yuksekligine inildikten ve settle_samples olcum toplandiktan sonra verilir.

Robot nesnelerin KONUMLARINI senaryo dosyasindan okur (gorev tanimi); sicaklik ve sinif
alanlarini okumaz. Sicakligi yalnizca sensorden ogrenir.

Yayinlar: /ra4/thermal/state (String), /ra4/thermal/alert (String),
          /ra4/thermal/result (String, JSON), /ra4/thermal/status (String, JSON, 10 Hz),
          /ra4/thermal/markers (MarkerArray), /ra4/gripper/attach (String, JSON),
          /gripper_controller/commands (Float64MultiArray)
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, replace

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Temperature
from std_msgs.msg import Float64MultiArray, String
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from ra4_control.kinematics import (JOINT_NAMES, default_geometry_path, load_geometry,
                                    tool_point, validate_joints)
from ra4_thermal.object_poses import ObjectPoseTracker
from ra4_thermal.thermal_core import (GRIP_STYLES, LABELS_TR, ZONES, Kalman1D, LevelClassifier,
                                      MotionHeights, ProbeMonitor, ThermalObject, jaw_ramp,
                                      jaw_shake, load_gripper, load_scene, object_center_offset,
                                      plan_object_targets, plan_place_targets, surface_distance)

ACTION_NAME = '/arm_controller/follow_joint_trajectory'
# Ara noktalarda hiz sifir verildigi icin kontrolcu kubik spline kullanir: en yuksek hiz
# ortalamanin 1.5 katidir. 1.75 ile eklem hiz siniri payla korunur (gz_ros2_control sinirlayici
# devreye girmez).
SPLINE_PEAK = 1.75
HOME = (0.0, 0.0, 0.0, 0.0)

COLORS = {
    'pending': (0.6, 0.6, 0.6), 'active': (0.95, 0.8, 0.1),
    'very_cold': (0.35, 0.20, 0.85), 'cold': (0.15, 0.45, 0.95), 'warm': (0.10, 0.75, 0.30),
    'hot': (0.95, 0.50, 0.10), 'very_hot': (0.90, 0.10, 0.10), 'unknown': (0.55, 0.55, 0.20),
}


@dataclass
class Target:
    name: str
    plan: dict | None
    status: str = 'pending'          # pending | active | <kademe> | unknown
    felt: float | None = None
    action: str = ''
    record: dict = field(default_factory=dict)
    place: dict | None = None
    heights: MotionHeights | None = None   # kademeye gore tutma yuksekligi


class ThermalReflex(Node):

    def __init__(self):
        super().__init__('thermal_reflex', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        p = self._param
        scene_file = str(self.declare_parameter('scene_file', '').value)
        if not scene_file:
            raise ValueError('scene_file parametresi gerekli')
        self.heights = MotionHeights(
            approach=p('approach_height', 0.16, 0.13, 0.30),
            probe=p('probe_height', 0.02, 0.008, 0.08),
            grasp_ratio=p('grasp_ratio', 0.5, 0.3, 0.9),
            transport_z=p('transport_z', 0.23, 0.15, 0.30),
            retreat=p('retreat_height', 0.25, 0.15, 0.35),
            retreat_back=p('retreat_back', 0.12, 0.0, 0.25))
        self.probe_descent_time = p('probe_descent_time', 5.0, 1.0, 30.0)
        self.move_speed = p('move_speed', 0.6, 0.1, 1.5)
        self.min_move_time = p('min_move_time', 1.5, 0.5, 10.0)
        self.reflex_time_hot = p('reflex_time_hot', 0.6, 0.3, 3.0)
        self.hot_hold_time = p('hot_hold_time', 1.0, 0.0, 5.0)
        self.reflex_time_cold = p('reflex_time_cold', 1.4, 0.5, 5.0)
        self.shiver_amplitude = p('shiver_amplitude', 0.25, 0.0, 0.5)
        self.shiver_count = int(p('shiver_count', 3, 0, 10))
        self.shiver_period = p('shiver_period', 0.5, 0.2, 2.0)
        self.grasp_descend_time = p('grasp_descend_time', 1.5, 0.5, 10.0)
        self.gripper_time = p('gripper_time', 0.8, 0.2, 5.0)
        self.lift_time = p('lift_time', 1.5, 0.5, 10.0)
        self.place_descend_time = p('place_descend_time', 1.5, 0.5, 10.0)
        self.invalid_timeout = p('invalid_timeout', 3.0, 0.5, 30.0)
        self.settle_timeout = p('settle_timeout', 10.0, 1.0, 60.0)
        self.start_delay = p('start_delay', 3.0, 0.0, 60.0)
        boundaries = (p('level_very_cold_max', 5.0, -50, 150), p('level_cold_max', 18.0, -50, 150),
                      p('level_warm_max', 38.0, -50, 150), p('level_hot_max', 50.0, -50, 150))
        self.monitor = ProbeMonitor(
            Kalman1D(p('kalman_process_var', 0.5, 1e-4, 100.0),
                     p('kalman_measurement_var', 1.0, 1e-4, 100.0)),
            LevelClassifier(boundaries, hysteresis=p('hysteresis', 1.5, 0.0, 5.0),
                            confirm=int(p('confirm_count', 4, 1, 100)),
                            reflex_hysteresis=p('reflex_hysteresis', 0.5, 0.0, 5.0)),
            settle_samples=int(p('settle_samples', 20, 1, 1000)))

        self.geom = load_geometry()
        self.grip = load_gripper(default_geometry_path())
        scene = load_scene(scene_file)
        self.scene_name = scene.name
        # Karar node'u sicakligi/sinifi bilmesin: o alanlari notr degerlerle degistir
        neutral = [ThermalObject(o.name, o.x, o.y, o.radius, o.height, math.nan, 'warm')
                   for o in scene.objects]
        self.tracker = ObjectPoseTracker(neutral)
        ordered = sorted(neutral, key=lambda o: math.atan2(o.y, o.x))   # taban acisina gore
        self.targets: list[Target] = []
        for o in ordered:
            try:
                plan = plan_object_targets(o, self.geom, self.grip, self.heights)
            except ValueError as exc:
                self.get_logger().error(f'{o.name} ulasilamiyor, atlanacak: {exc}')
                plan = None
            self.targets.append(Target(o.name, plan))
        self.zone_counts = {k: 0 for k in ZONES}

        self._client = ActionClient(self, FollowJointTrajectory, ACTION_NAME)
        self.q: np.ndarray | None = None
        self.create_subscription(JointState, '/joint_states', self._on_js, qos_profile_sensor_data)
        self.create_subscription(Temperature, '/ra4/ee_temperature', self._on_temp, 20)
        self.create_subscription(String, '/ra4/thermal/object_pose',
                                 lambda m: self.tracker.update_from_json(m.data), 50)
        self.pub_state = self.create_publisher(String, '/ra4/thermal/state', 10)
        self.pub_status = self.create_publisher(String, '/ra4/thermal/status', 10)
        self.pub_alert = self.create_publisher(String, '/ra4/thermal/alert', 10)
        self.pub_result = self.create_publisher(String, '/ra4/thermal/result', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/ra4/thermal/markers', 10)
        self.pub_attach = self.create_publisher(String, '/ra4/gripper/attach', 10)
        self.pub_grip = self.create_publisher(Float64MultiArray, '/gripper_controller/commands', 10)

        self.goal_seq = 0
        self.idx = -1
        self.state = ''
        self.created_t = self._now()
        self.task_t0: float | None = None
        self.descent_done = False
        self.bottom_t = 0.0
        self.grip_cmd: float | None = None
        self._jaw_seq: list = []        # (mutlak zaman, aci): kolla es zamanli cene hareketi
        self.gesture = 'open'           # panelde gosterilen kiskac hareketi
        self.held: str | None = None
        self._steps: list = []
        self._on_complete = None
        self._step_token = 0
        self._wait_until = None
        self._tick_count = 0
        self.create_timer(0.1, self._tick)
        self._enter('WAIT_SYSTEM')

    # ------------------------------------------------------------ yardimcilar
    def _param(self, name, default, lo, hi):
        v = float(self.declare_parameter(name, default).value)
        if not (math.isfinite(v) and lo <= v <= hi):
            raise ValueError(f'{name}={v} gecersiz, aralik [{lo}, {hi}]')
        return v

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _alert(self, text: str, level: str = 'info'):
        # rclpy her log cagrisi satirinin seviyesini sabitler; ayni satirdan farkli seviyede
        # log basilirsa ValueError atar. Bu yuzden her seviye ayri satirda.
        if level == 'warning':
            self.get_logger().warning(text)
        else:
            self.get_logger().info(text)
        self.pub_alert.publish(String(data=text))

    @property
    def current(self) -> Target:
        return self.targets[self.idx]

    def _obj(self, name: str) -> ThermalObject:
        return self.tracker.get(name)

    def _on_js(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        if all(n in index for n in JOINT_NAMES) and len(msg.position) >= len(msg.name):
            q = np.array([msg.position[index[n]] for n in JOINT_NAMES])
            if not np.all(np.isfinite(q)):
                self.get_logger().error(
                    'Eklem acilari gecersiz (NaN/inf): Gazebo fizik motoru kararsizlasti. '
                    'Simulasyonu kapatip yeniden baslatin (gzkill).', throttle_duration_sec=5.0)
                return
            self.q = q

    def _move_time(self, q_target) -> float:
        if self.q is None:
            return max(self.min_move_time, 4.0)
        delta = float(np.max(np.abs(np.asarray(q_target) - self.q)))
        return max(self.min_move_time, delta / self.move_speed)

    # ------------------------------------------------------------ hareket (asenkron)
    def _retime(self, points):
        """Her parcayi eklem hiz sinirlarina uyacak kadar uzatir (gerekirse sonrakileri kaydirir).
        Refleks gibi hizli hareketler boylece eklemlerin izin verdigi en kisa surede olur."""
        vmax = np.asarray(self.geom.velocity, dtype=float)
        prev_q = self.q
        prev_t, shift, out = 0.0, 0.0, []
        for q, t in points:
            q = np.asarray(q, dtype=float)
            t = t + shift
            if prev_q is not None:
                need = float(np.max(np.abs(q - prev_q) * SPLINE_PEAK / vmax))
                if t - prev_t < need:
                    shift += prev_t + need - t
                    t = prev_t + need
            out.append((q, t))
            prev_q, prev_t = q, t
        return out

    def _send(self, points, on_done):
        """points: [(q, t_from_start_s), ...]. Yeni hedef eskisini kontrolcude iptal eder."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        for q, t in self._retime(points):
            q = validate_joints(q, self.geom)
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.velocities = [0.0] * len(JOINT_NAMES)
            sec = int(math.floor(t))
            pt.time_from_start = Duration(sec=sec, nanosec=int((t - sec) * 1e9))
            goal.trajectory.points.append(pt)
        self.goal_seq += 1
        seq = self.goal_seq
        fut = self._client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self._on_goal_response(f, seq, on_done))

    def _on_goal_response(self, fut, seq, on_done):
        if seq != self.goal_seq:
            return
        handle = fut.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('Yorunge hedefi kabul edilmedi')
            on_done(False)
            return
        handle.get_result_async().add_done_callback(
            lambda rf: self._on_result(rf, seq, on_done))

    def _on_result(self, rf, seq, on_done):
        if seq != self.goal_seq:          # daha yeni bir hedefle iptal edildi (refleks)
            return
        res = rf.result()
        ok = res is not None and res.result.error_code == FollowJointTrajectory.Result.SUCCESSFUL
        if not ok:
            self.get_logger().warning(f'Hareket basarisiz ya da iptal edildi (durum: {self.state})')
        on_done(ok)

    def _set_gripper(self, s: float) -> bool:
        """Cene kapanma komutu (rad, 0 = acik). Komut degistiyse True (beklemek gerekir)."""
        s = min(max(float(s), self.grip.jaw_wide_open), self.grip.jaw_travel)
        changed = self.grip_cmd is None or abs(s - self.grip_cmd) > 1e-6
        self.grip_cmd = s
        self.pub_grip.publish(Float64MultiArray(data=[s, s]))
        return changed

    # ------------------------------------------------------------ adim calistirici
    def _run(self, steps, on_complete):
        self._steps = list(steps)
        self._on_complete = on_complete
        self._next_step()

    def _cancel_steps(self):
        self._steps, self._on_complete, self._wait_until = [], None, None
        self._step_token += 1

    def _next_step(self):
        if not self._steps:
            cb, self._on_complete = self._on_complete, None
            if cb:
                cb()
            return
        kind, *args = self._steps.pop(0)
        self._step_token += 1
        tok = self._step_token
        if kind == 'move':
            self._send(args[0], lambda ok: self._step_done(tok, ok))
        elif kind == 'grip':
            # ('grip', aci) ya da ('grip', aci, sure): sure > 0 ise cene yavasca kapanir/acilir
            self._jaw_seq = []
            target = float(args[0])
            duration = float(args[1]) if len(args) > 1 else None
            if duration and self.grip_cmd is not None and abs(target - self.grip_cmd) > 1e-6:
                self._play_jaw(jaw_ramp(self.grip_cmd, target, duration))
                self._wait_until = (self._now() + duration + 0.3, tok)
            elif self._set_gripper(target):
                wait = self.gripper_time if duration is None else 0.4
                self._wait_until = (self._now() + wait, tok)
            else:
                self._step_done(tok)
        elif kind == 'jaw':
            # cene dizisini baslatip hemen sonraki adima gec (kol hareketiyle es zamanli)
            self._play_jaw(args[0])
            self._step_done(tok)
        elif kind == 'wait':
            self._wait_until = (self._now() + float(args[0]), tok)
        elif kind == 'attach':
            name, offset = args
            self.held = name
            self.pub_attach.publish(String(data=json.dumps(
                {'action': 'attach', 'object': name, 'offset': round(offset, 5)})))
            self._step_done(tok)
        elif kind == 'detach':
            self.pub_attach.publish(String(data=json.dumps(
                {'action': 'detach', 'object': args[0]})))
            self.held = None
            self._step_done(tok)
        else:
            raise ValueError(f'bilinmeyen adim: {kind}')

    def _play_jaw(self, points):
        now = self._now()
        self._jaw_seq = sorted((now + float(dt), float(v)) for dt, v in points)

    def _step_done(self, tok, ok=True):
        if tok != self._step_token:
            return
        self._next_step()

    # ------------------------------------------------------------ durum makinesi
    def _enter(self, state: str):
        self.state = state
        self.pub_state.publish(String(data=state))
        self.get_logger().info(f'[durum] {state}')
        getattr(self, f'_enter_{state.lower()}', lambda: None)()

    def _enter_home(self):
        self._run([('grip', 0.0), ('move', [(HOME, self._move_time(HOME))])],
                  lambda: self._enter('SELECT'))

    def _enter_select(self):
        if self.task_t0 is None:
            self.task_t0 = self._now()
        self.idx += 1
        while self.idx < len(self.targets) and self.current.plan is None:
            self._finish('unknown', 'unreachable', next_state=False)
            self.idx += 1
        if self.idx >= len(self.targets):
            self._enter('DONE')
            return
        t = self.current
        t.status = 'active'
        t.record = {'object': t.name, 'order': self.idx + 1, 't_start': self._now()}
        self._enter('APPROACH')

    def _enter_approach(self):
        self.gesture = 'open'
        q = self.current.plan['approach']
        self._run([('grip', 0.0), ('move', [(q, self._move_time(q))])],
                  lambda: self._enter('PROBE'))

    def _enter_probe(self):
        self.monitor.reset()
        self.descent_done = False
        self._send([(self.current.plan['probe'], self.probe_descent_time)], self._descent_done)

    def _descent_done(self, ok):
        if self.state != 'PROBE':
            return
        self.descent_done = True
        self.bottom_t = self._now()

    def _on_temp(self, msg: Temperature):
        if self.state != 'PROBE':
            return
        value = msg.temperature if math.isfinite(msg.temperature) else None
        decision = self.monitor.add(value, at_bottom=self.descent_done)
        if decision:
            self._decide(decision)

    def _decide(self, label: str):
        t = self.current
        t.felt = self.monitor.estimate
        d = None
        if self.q is not None:
            d = surface_distance(tool_point(self.q, self.geom, self.grip.palm_length),
                                 self._obj(t.name))
        t.status = label
        t.record.update({
            'predicted': label, 't_decision': self._now(),
            'felt_estimate': None if t.felt is None else round(t.felt, 2),
            'decision_distance_m': None if d is None else round(d, 4),
            'valid_samples': self.monitor.valid_count})
        felt = '-' if t.felt is None else f'{t.felt:.1f} C'
        name = LABELS_TR.get(label, label)
        if label == 'very_hot':
            self._alert(f'{name}! {t.name}: hissedilen {felt} -> refleksle geri cekiliyor',
                        'warning')
            self._enter('HOT_REFLEX')
        elif label == 'very_cold':
            self._alert(f'{name}! {t.name}: hissedilen {felt} -> geri cekiliyor', 'warning')
            self._enter('COLD_REFLEX')
        elif label in ZONES:
            self._alert(f'{name} {t.name}: hissedilen {felt} -> tutuluyor, {name} bolgeye')
            self._enter('GRASP')
        else:
            self._alert(f'{t.name}: algilama alaninda gecerli olcum yok', 'warning')
            self._enter('NO_READING')

    def _enter_hot_reflex(self):
        # El yanar gibi: ceneler aninda ardina kadar acilir, kol hizla cekilir, sonra ceneler
        # iki kez silkelenir.
        q = self.current.plan['retreat']
        t1 = self.reflex_time_hot
        w = self.grip.jaw_wide_open
        seq = [(0.0, w)] + jaw_shake(t1 + 0.1, w, 0.0, 2, 0.2) + [(t1 + self.hot_hold_time, 0.0)]
        self.gesture = 'flinch'
        self._run([('jaw', seq), ('move', [(q, t1), (q, t1 + self.hot_hold_time)])],
                  lambda: self._finish('very_hot', 'rejected'))

    def _enter_cold_reflex(self):
        q = np.array(self.current.plan['retreat'])
        t = self.reflex_time_cold
        pts = [(q, t)]
        half = self.shiver_period / 2.0
        for i in range(self.shiver_count * 2):
            t += half
            dq = np.zeros(4)
            dq[3] = self.shiver_amplitude * (1 if i % 2 == 0 else -1)
            q_s = q + dq
            if all(self.geom.lower[k] <= q_s[k] <= self.geom.upper[k] for k in range(4)):
                pts.append((q_s, t))
        pts.append((q, t + half))
        # Usuyen el gibi: cekilirken ceneler yumruk olur, titreme boyunca takirdar, sonra acilir.
        fist = self.grip.jaw_travel
        seq = jaw_ramp(0.0, fist, min(0.8, self.reflex_time_cold))
        seq += jaw_shake(self.reflex_time_cold, fist - 0.3, fist, self.shiver_count, half)
        seq.append((t + half, 0.0))
        self.gesture = 'clench'
        self._run([('jaw', seq), ('move', pts)], lambda: self._finish('very_cold', 'rejected'))

    def _enter_grasp(self):
        t = self.current
        obj = self._obj(t.name)
        style = GRIP_STYLES[t.status]
        t.heights = replace(self.heights, grasp_ratio=style.grasp_ratio)
        try:
            plan = plan_object_targets(obj, self.geom, self.grip, t.heights)
        except ValueError as exc:
            self.get_logger().warning(f'{t.name}: kademe tutusu ulasilamiyor ({exc}), normal tutus')
            plan, t.heights = t.plan, self.heights
        self.gesture = f'grip_{t.status}'
        self._run([
            ('move', [(plan['grasp'], self.grasp_descend_time)]),
            ('grip', self.grip.close_command(obj.radius), style.close_time),
            ('attach', t.name, object_center_offset(obj, t.heights)),
            ('move', [(plan['lift'], self.lift_time / style.carry_speed)]),
        ], lambda: self._enter('TRANSPORT'))

    def _enter_transport(self):
        t = self.current
        zone = ZONES[t.status]
        slot = self.zone_counts[t.status] % 3
        self.zone_counts[t.status] += 1
        obj = self._obj(t.name)
        try:
            t.place = plan_place_targets(zone.slot(slot), zone, obj.height, self.geom,
                                         self.grip, t.heights or self.heights)
        except ValueError as exc:
            self.get_logger().error(f'Bolge yuvasina ulasilamiyor: {exc}')
            self._finish(t.status, 'unreachable')
            return
        t.record.update({'zone': t.status, 'slot': slot})
        q = t.place['above']
        speed = GRIP_STYLES[t.status].carry_speed
        self._run([('move', [(q, max(1.0, self._move_time(q) / speed))])],
                  lambda: self._enter('PLACE'))

    def _enter_place(self):
        t = self.current
        style = GRIP_STYLES[t.status]
        steps = [('move', [(t.place['place'], self.place_descend_time / style.carry_speed)]),
                 ('detach', t.name)]
        if style.shake_after_release:
            # sicak nesneyi birakinca ceneler ardina kadar acilip silkelenir (kalkarken)
            w = self.grip.jaw_wide_open
            seq = [(0.0, w)] + jaw_shake(0.3, w, 0.0, 2, 0.2) + [(1.1, 0.0)]
            steps += [('jaw', seq), ('wait', 0.2)]
        else:
            steps.append(('grip', 0.0, style.open_time))
        steps.append(('move', [(t.place['above'], self.lift_time / style.carry_speed)]))

        def on_released():
            self.gesture = 'open'
            self._finish(t.status, t.status)
        self.gesture = 'shake' if style.shake_after_release else 'release'
        self._run(steps, on_released)

    def _enter_no_reading(self):
        self.gesture = 'open'
        q = self.current.plan['approach']
        self._run([('move', [(q, max(1.5, self._move_time(q)))])],
                  lambda: self._finish('unknown', 'no_reading'))

    def _finish(self, label: str, action: str, next_state: bool = True):
        t = self.current
        t.status = label
        t.action = action
        rec = dict(t.record) or {'object': t.name, 'order': self.idx + 1}
        rec.setdefault('predicted', label)
        rec.update({'type': 'object', 'scene': self.scene_name, 'action': action,
                    't_end': self._now()})
        self.pub_result.publish(String(data=json.dumps(rec)))
        if next_state:
            self._enter('SELECT')

    def _enter_done(self):
        total = None if self.task_t0 is None else self._now() - self.task_t0
        summary = {'type': 'summary', 'scene': self.scene_name, 'n_objects': len(self.targets),
                   'total_time_s': None if total is None else round(total, 2),
                   'predictions': {t.name: t.status for t in self.targets}}
        self.pub_result.publish(String(data=json.dumps(summary)))
        self._alert(f'Gorev tamamlandi: {len(self.targets)} nesne, sure '
                    f'{summary["total_time_s"]} s (sim)')
        self._run([('grip', 0.0), ('move', [(HOME, self._move_time(HOME))])], None)

    # ------------------------------------------------------------ periyodik
    def _tick(self):
        now = self._now()
        self._tick_count += 1
        while self._jaw_seq and self._jaw_seq[0][0] <= now:
            self._set_gripper(self._jaw_seq.pop(0)[1])
        if self._wait_until is not None and now >= self._wait_until[0]:
            tok = self._wait_until[1]
            self._wait_until = None
            self._step_done(tok)
        if self.state == 'WAIT_SYSTEM':
            ready = self._client.server_is_ready() and self.q is not None
            if ready and now - self.created_t >= self.start_delay:
                self._enter('HOME')
            elif self._tick_count % 50 == 0:
                self.get_logger().info('Kontrolcu ve /joint_states bekleniyor...')
        elif self.state == 'PROBE' and self.descent_done:
            waited = now - self.bottom_t
            if self.monitor.settled == 0 and waited > self.invalid_timeout:
                self._decide('unknown')
            elif waited > self.settle_timeout:
                self._decide('unknown')
        self._publish_status()
        if self._tick_count % 5 == 0:
            self._publish_markers()
        if self._tick_count % 10 == 0:
            self.pub_state.publish(String(data=self.state))

    def _publish_status(self):
        t = self.current if 0 <= self.idx < len(self.targets) else None
        est = self.monitor.estimate if self.state == 'PROBE' else None
        lvl = self.monitor.classifier.label if self.state == 'PROBE' else None
        decided = t.status if t is not None and t.status in LABELS_TR else None
        self.pub_status.publish(String(data=json.dumps({
            'state': self.state, 'object': None if t is None else t.name, 'held': self.held,
            'estimate': None if est is None else round(est, 2), 'level': lvl,
            'decided': decided,
            'felt': None if t is None or t.felt is None else round(t.felt, 2),
            'gesture': self.gesture,
            'done': sum(1 for x in self.targets if x.action), 'total': len(self.targets)})))

    def _marker(self, ns, mid, mtype, stamp):
        m = Marker()
        m.header.frame_id, m.header.stamp = 'world', stamp
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def _publish_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, (label, zone) in enumerate(ZONES.items()):
            cx, cy = zone.center
            m = self._marker('zones', i, Marker.CUBE, stamp)
            m.pose.position.x, m.pose.position.y = cx, cy
            m.pose.position.z = zone.thickness / 2
            yaw = math.radians(zone.azimuth_deg)
            m.pose.orientation.z, m.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            m.scale.x, m.scale.y, m.scale.z = zone.size_radial, zone.size_tangential, zone.thickness
            m.color.r, m.color.g, m.color.b, m.color.a = (*zone.color, 0.6)
            txt = self._marker('zone_labels', i, Marker.TEXT_VIEW_FACING, stamp)
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = cx, cy, 0.03
            txt.scale.z = 0.03
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = f'{LABELS_TR[label]} BOLGE'
            arr.markers += [m, txt]
        for i, t in enumerate(self.targets):
            o = self._obj(t.name)
            c = COLORS.get(t.status, COLORS['pending'])
            cyl = self._marker('objects', i, Marker.CYLINDER, stamp)
            cyl.pose.position.x, cyl.pose.position.y = o.x, o.y
            cyl.pose.position.z = o.z0 + o.height / 2.0
            cyl.scale.x = cyl.scale.y = 2 * o.radius + 0.004
            cyl.scale.z = o.height + 0.004
            cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = (*c, 0.85)
            txt = self._marker('labels', i, Marker.TEXT_VIEW_FACING, stamp)
            txt.pose.position.x, txt.pose.position.y = o.x, o.y
            txt.pose.position.z = o.top_z + 0.06
            txt.scale.z = 0.03
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            label = t.name
            if t.status in LABELS_TR:
                label += f'\n{LABELS_TR[t.status]}'
                if t.felt is not None:
                    label += f' {t.felt:.1f}C'
            txt.text = label
            arr.markers += [cyl, txt]
        self.pub_markers.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = ThermalReflex()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError:
        # Ctrl-C/launch kapanisinda baglam kapanirken bekleyen mesaj alinamazsa
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
