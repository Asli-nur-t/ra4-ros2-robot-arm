"""Tutulan nesneyi tutucuyla birlikte tasir (simulasyonda "tutma").

Parmaklar kapandiginda karar node'u /ra4/gripper/attach konusuna
    {"action": "attach", "object": "obj_3", "offset": 0.007}
yayinlar. Bu node o andan itibaren nesneyi Gazebo'da tutma noktasinin (TCP) altina tasir:
    nesne merkezi = TCP + offset * (arac ekseni)     (arac dik asagi bakarken TCP'nin altinda)
Birakmada {"action": "detach", "object": "obj_3"} gelir; nesne son konumunda kalir.

Neden surtunmeyle tutma degil? Gazebo'da cene-nesne temasi kucuk zaman adimlarinda nesneyi
kaydirip firlatabiliyor; canli demoda guvenilir olmasi icin nesne tutucuya "baglanir".
Parmaklar yine gercek eklemlerdir ve nesneyi saracak kadar kapanir.

Gazebo tarafi: /world/<world>/set_pose servisi (ros_gz_bridge ile ROS'a koprulenir).
Yayinlar: /ra4/thermal/object_pose (String, JSON) - sensor ve gorsellestirici icin.
"""
from __future__ import annotations

import json
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Pose
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from ra4_control.kinematics import (JOINT_NAMES, default_geometry_path, forward_kinematics,
                                    load_geometry)
from ra4_thermal.object_poses import pose_message
from ra4_thermal.thermal_core import load_gripper, load_scene

MAX_MSG_BYTES = 1024


class ObjectCarrier(Node):

    def __init__(self):
        super().__init__('object_carrier', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        scene_file = str(self.declare_parameter('scene_file', '').value)
        if not scene_file:
            raise ValueError('scene_file parametresi gerekli')
        world = str(self.declare_parameter('world_name', 'ra4_world').value)
        if not world.replace('_', '').isalnum():
            raise ValueError('world_name yalnizca harf, rakam ve _ icermeli')
        rate = float(self.declare_parameter('rate_hz', 10.0).value)
        if not 1.0 <= rate <= 50.0:
            raise ValueError('rate_hz 1..50 olmali')
        self.heights = {o.name: o.height for o in load_scene(scene_file).objects}
        self.geom = load_geometry()
        self.tcp = load_gripper(default_geometry_path()).tcp_offset

        self.q: np.ndarray | None = None
        self.held: str | None = None
        self.offset = 0.0
        self._pending = None
        self._warned = False
        self.client = self.create_client(SetEntityPose, f'/world/{world}/set_pose')
        self.create_subscription(JointState, '/joint_states', self._on_js, qos_profile_sensor_data)
        self.create_subscription(String, '/ra4/gripper/attach', self._on_cmd, 10)
        self.pub_pose = self.create_publisher(String, '/ra4/thermal/object_pose', 20)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(f'Nesne tasiyici hazir (servis: /world/{world}/set_pose, {rate} Hz)')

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

    def _on_cmd(self, msg: String):
        if len(msg.data) > MAX_MSG_BYTES:
            return
        try:
            d = json.loads(msg.data)
            action, name = d['action'], d['object']
        except (ValueError, KeyError, TypeError):
            self.get_logger().warning('Gecersiz tutucu komutu atlandi')
            return
        if name not in self.heights:
            self.get_logger().warning(f'Bilinmeyen nesne: {name!r}')
            return
        if action == 'attach':
            offset = float(d.get('offset', 0.0))
            if not (math.isfinite(offset) and -0.1 <= offset <= 0.1):
                self.get_logger().warning('Gecersiz offset')
                return
            self.held, self.offset = name, offset
            self.get_logger().info(f'{name} tutuldu')
            self._update(force=True)
        elif action == 'detach' and self.held == name:
            self._update(force=True)
            self.get_logger().info(f'{name} birakildi')
            self.held = None

    def _center(self):
        T = forward_kinematics(self.q, self.geom)
        z_axis = T[:3, 2]
        tcp = T[:3, 3] + self.tcp * z_axis
        return tcp + self.offset * z_axis

    def _update(self, force: bool = False):
        if self.held is None or self.q is None:
            return
        if self._pending is not None and not self._pending.done() and not force:
            return                       # onceki istek bitmeden yenisini gonderme
        if not self.client.service_is_ready():
            if not self._warned:
                self.get_logger().warning('set_pose servisi hazir degil (kopru calisiyor mu?)')
                self._warned = True
            return
        c = self._center()
        req = SetEntityPose.Request()
        req.entity = Entity()
        req.entity.name = self.held
        req.entity.type = Entity.MODEL
        req.pose = Pose()
        req.pose.position.x, req.pose.position.y, req.pose.position.z = (float(v) for v in c)
        req.pose.orientation.w = 1.0
        self._pending = self.client.call_async(req)
        self._pending.add_done_callback(self._on_response)
        z0 = float(c[2]) - self.heights[self.held] / 2.0
        self.pub_pose.publish(String(data=pose_message(self.held, float(c[0]), float(c[1]), z0)))

    def _on_response(self, fut):
        res = fut.result()
        if res is None or not res.success:
            if not self._warned:
                self.get_logger().warning('set_pose basarisiz (nesne statik mi / adi dogru mu?)')
                self._warned = True

    def _tick(self):
        self._update()


def main(args=None):
    rclpy.init(args=args)
    node = ObjectCarrier()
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
