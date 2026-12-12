"""Karar mekanizmasi: sicaklik olcumunu isleyip robotun davranisini secen durum makinesi.

Durumlar (durum diyagrami README'de):
  WAIT_SYSTEM -> HOME -> SELECT -> APPROACH -> PROBE -> { HOT_REFLEX | COLD_REFLEX |
                                                          WARM_HOLD  | NO_READING } -> SELECT ...
  SELECT (nesne kalmadi) -> DONE

Davranislar (gozle ayirt edilebilir):
  HOT_REFLEX  : cok hizli (0.6 s) yukari-geri cekilme, 1 s bekleme, "SICAK" uyarisi
  COLD_REFLEX : daha yavas geri cekilme + bilekte 3 kez "titreme", "SOGUK" uyarisi
  WARM_HOLD   : nesneye iner, 2 s "tutar", kalkar, "ILIK - guvenli" mesaji
  NO_READING  : olcum yuksekliginde gecerli olcum gelmezse nesneyi "olcum yok" olarak isaretler

Gurultuye dayaniklilik: Kalman filtresi + histerezis + onay sayaci (thermal_core.ProbeMonitor).
Sicak/soguk refleksi inis sirasinda, esik onaylandigi anda tetiklenir (insan gibi: dokunmadan
once el cekilir). Ilik kararini vermek icin olcum yuksekligine inip settle_samples olcum beklenir.

Robot nesnelerin KONUMLARINI senaryo dosyasindan okur (gorev tanimi); sicaklik ve sinif
alanlarini okumaz. Sicakligi yalnizca sensorden ogrenir.

Yayinlar: /ra4/thermal/state (String), /ra4/thermal/alert (String),
          /ra4/thermal/result (String, JSON), /ra4/thermal/markers (MarkerArray)
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Temperature
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint
from visualization_msgs.msg import Marker, MarkerArray

from ra4_control.kinematics import JOINT_NAMES, ee_position, load_geometry, validate_joints
from ra4_thermal.thermal_core import (LABELS_TR, HysteresisClassifier, Kalman1D, ProbeHeights,
                                      ProbeMonitor, ThermalObject, load_scene,
                                      plan_joint_targets, surface_distance)

ACTION_NAME = '/arm_controller/follow_joint_trajectory'
HOME = (0.0, 0.0, 0.0, 0.0)

COLORS = {
    'pending': (0.6, 0.6, 0.6), 'active': (0.95, 0.8, 0.1), 'hot': (0.9, 0.1, 0.1),
    'cold': (0.15, 0.35, 0.95), 'warm': (0.1, 0.75, 0.25), 'unknown': (0.6, 0.2, 0.7),
}


@dataclass
class Target:
    obj: ThermalObject           # yalnizca konum/boyut kullanilir
    plan: dict | None
    status: str = 'pending'      # pending | active | hot | cold | warm | unknown
    felt: float | None = None
    record: dict = field(default_factory=dict)


class ThermalReflex(Node):

    def __init__(self):
        super().__init__('thermal_reflex', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        p = self._param
        scene_file = str(self.declare_parameter('scene_file', '').value)
        if not scene_file:
            raise ValueError('scene_file parametresi gerekli')
        self.heights = ProbeHeights(
            approach=p('approach_height', 0.16, 0.13, 0.30),
            probe=p('probe_height', 0.02, 0.013, 0.08),
            touch=p('touch_height', 0.014, 0.012, 0.05),
            retreat=p('retreat_height', 0.25, 0.15, 0.35),
            retreat_back=p('retreat_back', 0.12, 0.0, 0.25))
        self.probe_descent_time = p('probe_descent_time', 5.0, 1.0, 30.0)
        self.move_speed = p('move_speed', 0.6, 0.1, 1.5)
        self.min_move_time = p('min_move_time', 2.0, 0.5, 10.0)
        self.reflex_time_hot = p('reflex_time_hot', 0.6, 0.3, 3.0)
        self.hot_hold_time = p('hot_hold_time', 1.0, 0.0, 5.0)
        self.reflex_time_cold = p('reflex_time_cold', 1.4, 0.5, 5.0)
        self.shiver_amplitude = p('shiver_amplitude', 0.25, 0.0, 0.5)
        self.shiver_count = int(p('shiver_count', 3, 0, 10))
        self.shiver_period = p('shiver_period', 0.5, 0.2, 2.0)
        self.touch_time = p('touch_time', 1.5, 0.5, 5.0)
        self.hold_time = p('hold_time', 2.0, 0.0, 10.0)
        self.invalid_timeout = p('invalid_timeout', 3.0, 0.5, 30.0)
        self.settle_timeout = p('settle_timeout', 10.0, 1.0, 60.0)
        self.start_delay = p('start_delay', 3.0, 0.0, 60.0)
        self.monitor = ProbeMonitor(
            Kalman1D(p('kalman_process_var', 0.5, 1e-4, 100.0),
                     p('kalman_measurement_var', 1.0, 1e-4, 100.0)),
            HysteresisClassifier(hot_on=p('hot_on', 45.0, -50, 150),
                                 hot_off=p('hot_off', 42.0, -50, 150),
                                 cold_on=p('cold_on', 15.0, -50, 150),
                                 cold_off=p('cold_off', 18.0, -50, 150),
                                 confirm=int(p('confirm_count', 4, 1, 100))),
            settle_samples=int(p('settle_samples', 20, 1, 1000)))

        self.geom = load_geometry()
        scene = load_scene(scene_file)
        self.scene_name = scene.name
        # Ziyaret sirasi: taban acisina gore (gereksiz donusleri azaltir)
        ordered = sorted(scene.objects, key=lambda o: math.atan2(o.y, o.x))
        self.targets: list[Target] = []
        for o in ordered:
            # Karar node'u sicakligi/sinifi bilmesin: o alanlari notr degerlerle degistir
            pos_only = ThermalObject(o.name, o.x, o.y, o.radius, o.height, math.nan, 'warm')
            try:
                plan = plan_joint_targets(pos_only, self.geom, self.heights)
            except ValueError as exc:
                self.get_logger().error(f'{o.name} ulasilamiyor, atlanacak: {exc}')
                plan = None
            self.targets.append(Target(pos_only, plan))

        self._client = ActionClient(self, FollowJointTrajectory, ACTION_NAME)
        self.q: np.ndarray | None = None
        self.create_subscription(JointState, '/joint_states', self._on_js, qos_profile_sensor_data)
        self.create_subscription(Temperature, '/ra4/ee_temperature', self._on_temp, 20)
        self.pub_state = self.create_publisher(String, '/ra4/thermal/state', 10)
        self.pub_alert = self.create_publisher(String, '/ra4/thermal/alert', 10)
        self.pub_result = self.create_publisher(String, '/ra4/thermal/result', 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/ra4/thermal/markers', 10)

        self.goal_seq = 0
        self.idx = -1
        self.state = ''
        self.state_t0 = self._now()
        self.created_t = self._now()
        self.task_t0: float | None = None
        self.descent_done = False
        self.bottom_t = 0.0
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
        getattr(self.get_logger(), level)(text)
        self.pub_alert.publish(String(data=text))

    @property
    def current(self) -> Target:
        return self.targets[self.idx]

    def _on_js(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        if all(n in index for n in JOINT_NAMES) and len(msg.position) >= len(msg.name):
            self.q = np.array([msg.position[index[n]] for n in JOINT_NAMES])

    def _move_time(self, q_target) -> float:
        if self.q is None:
            return max(self.min_move_time, 4.0)
        delta = float(np.max(np.abs(np.asarray(q_target) - self.q)))
        return max(self.min_move_time, delta / self.move_speed)

    # ------------------------------------------------------------ hareket (asenkron)
    def _send(self, points, on_done):
        """points: [(q, t_from_start_s), ...]. Yeni hedef eskisini kontrolcude iptal eder."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(JOINT_NAMES)
        for q, t in points:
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

    # ------------------------------------------------------------ durum makinesi
    def _enter(self, state: str):
        self.state = state
        self.state_t0 = self._now()
        self.pub_state.publish(String(data=state))
        self.get_logger().info(f'[durum] {state}')
        getattr(self, f'_enter_{state.lower()}', lambda: None)()

    def _enter_home(self):
        self._send([(HOME, self._move_time(HOME))], lambda ok: self._enter('SELECT'))

    def _enter_select(self):
        if self.task_t0 is None:
            self.task_t0 = self._now()
        self.idx += 1
        while self.idx < len(self.targets) and self.current.plan is None:
            self._finish_object('unknown', reason='unreachable', next_state=False)
            self.idx += 1
        if self.idx >= len(self.targets):
            self._enter('DONE')
            return
        t = self.current
        t.status = 'active'
        t.record = {'object': t.obj.name, 'order': self.idx + 1, 't_start': self._now()}
        self._enter('APPROACH')

    def _enter_approach(self):
        q = self.current.plan['approach']
        self._send([(q, self._move_time(q))], self._approach_done)

    def _approach_done(self, ok):
        if self.state != 'APPROACH':
            return
        if not ok:
            self._finish_object('unknown', reason='motion_failed')
            return
        self._enter('PROBE')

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
            d = surface_distance(ee_position(self.q, self.geom), t.obj)
        t.record.update({
            'predicted': label, 't_decision': self._now(),
            'felt_estimate': None if t.felt is None else round(t.felt, 2),
            'decision_distance_m': None if d is None else round(d, 4),
            'valid_samples': self.monitor.valid_count})
        felt = '-' if t.felt is None else f'{t.felt:.1f} C'
        if label == 'hot':
            self._alert(f'SICAK! {t.obj.name}: hissedilen {felt} -> refleksle geri cekiliyor',
                        'warning')
            self._enter('HOT_REFLEX')
        elif label == 'cold':
            self._alert(f'SOGUK! {t.obj.name}: hissedilen {felt} -> geri cekiliyor', 'warning')
            self._enter('COLD_REFLEX')
        elif label == 'warm':
            self._alert(f'ILIK {t.obj.name}: hissedilen {felt} -> guvenli, tutuluyor')
            self._enter('WARM_HOLD')
        else:
            self._alert(f'{t.obj.name}: algilama alaninda gecerli olcum yok', 'warning')
            self._enter('NO_READING')

    def _enter_hot_reflex(self):
        q = self.current.plan['retreat']
        t1 = self.reflex_time_hot
        self._send([(q, t1), (q, t1 + self.hot_hold_time)],
                   lambda ok: self._finish_object('hot'))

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
            if not all(self.geom.lower[k] <= q_s[k] <= self.geom.upper[k] for k in range(4)):
                continue
            pts.append((q_s, t))
        pts.append((q, t + half))
        self._send(pts, lambda ok: self._finish_object('cold'))

    def _enter_warm_hold(self):
        plan = self.current.plan
        t1 = self.touch_time
        t2 = t1 + self.hold_time
        self._send([(plan['touch'], t1), (plan['touch'], t2), (plan['approach'], t2 + 1.5)],
                   lambda ok: self._finish_object('warm'))

    def _enter_no_reading(self):
        q = self.current.plan['approach']
        self._send([(q, max(1.5, self._move_time(q)))], lambda ok: self._finish_object('unknown'))

    def _finish_object(self, label: str, reason: str = '', next_state: bool = True):
        t = self.current
        t.status = label
        rec = dict(t.record) or {'object': t.obj.name, 'order': self.idx + 1}
        rec.setdefault('predicted', label)
        rec.update({'type': 'object', 'scene': self.scene_name, 't_end': self._now()})
        if reason:
            rec['reason'] = reason
        self.pub_result.publish(String(data=json.dumps(rec)))
        if next_state:
            self._enter('SELECT')

    def _enter_done(self):
        total = None if self.task_t0 is None else self._now() - self.task_t0
        summary = {'type': 'summary', 'scene': self.scene_name, 'n_objects': len(self.targets),
                   'total_time_s': None if total is None else round(total, 2),
                   'predictions': {t.obj.name: t.status for t in self.targets}}
        self.pub_result.publish(String(data=json.dumps(summary)))
        self._alert(f'Gorev tamamlandi: {len(self.targets)} nesne, sure '
                    f'{summary["total_time_s"]} s (sim)')
        self._send([(HOME, self._move_time(HOME))], lambda ok: None)

    # ------------------------------------------------------------ periyodik
    def _tick(self):
        now = self._now()
        self._tick_count += 1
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
        if self._tick_count % 5 == 0:
            self._publish_markers()
        if self._tick_count % 10 == 0:
            self.pub_state.publish(String(data=self.state))

    def _publish_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, t in enumerate(self.targets):
            o = t.obj
            c = COLORS.get(t.status, COLORS['pending'])
            cyl = Marker()
            cyl.header.frame_id = 'world'
            cyl.header.stamp = stamp
            cyl.ns, cyl.id, cyl.type, cyl.action = 'objects', i, Marker.CYLINDER, Marker.ADD
            cyl.pose.position.x, cyl.pose.position.y = o.x, o.y
            cyl.pose.position.z = o.height / 2.0
            cyl.pose.orientation.w = 1.0
            cyl.scale.x = cyl.scale.y = 2 * o.radius + 0.004
            cyl.scale.z = o.height + 0.004
            cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = (*c, 0.85)
            txt = Marker()
            txt.header = cyl.header
            txt.ns, txt.id, txt.type, txt.action = 'labels', i, Marker.TEXT_VIEW_FACING, Marker.ADD
            txt.pose.position.x, txt.pose.position.y = o.x, o.y
            txt.pose.position.z = o.height + 0.07
            txt.pose.orientation.w = 1.0
            txt.scale.z = 0.035
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            label = o.name
            if t.status in LABELS_TR:
                label += f'\n{LABELS_TR[t.status]}'
                if t.felt is not None:
                    label += f' {t.felt:.1f}C'
            txt.text = label
            arr.markers += [cyl, txt]
        if self.q is not None:
            ee = ee_position(self.q, self.geom)
            m = Marker()
            m.header.frame_id, m.header.stamp = 'world', stamp
            m.ns, m.id, m.type, m.action = 'sensor', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = ee[0], ee[1], ee[2] + 0.06
            m.pose.orientation.w = 1.0
            m.scale.z = 0.03
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.9, 0.3, 1.0
            est = self.monitor.estimate if self.state == 'PROBE' else None
            m.text = f'{self.state}' + ('' if est is None else f'\n{est:.1f} C')
            arr.markers.append(m)
        self.pub_markers.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = ThermalReflex()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
