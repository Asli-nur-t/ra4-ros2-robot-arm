"""Sanal sicaklik sensoru: sensor noktasi ile nesneler arasindaki mesafeden sicaklik uretir.

Sensor tutucunun avuc yuzundedir (thermo_sensor_link = tool0 + palm_length, arac ekseninde).

Abone   : /joint_states              -> duz kinematikle sensor noktasinin konumu
          /ra4/thermal/object_pose   -> tasinan nesnelerin guncel konumu (object_carrier)
Yayinlar: /ra4/ee_temperature        sensor_msgs/Temperature  (C, gurultulu)
          /ra4/ee_temperature/valid  std_msgs/Bool            (algilama alaninda nesne var mi)

Algilama alaninda (detection_range) nesne yoksa olcum gecersizdir:
temperature = NaN ve valid = false yayinlanir.

Sensor modeli ve gurultu: ra4_thermal/thermal_core.py basindaki aciklamaya bakiniz.
"""
from __future__ import annotations

import math
import random

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, Temperature
from std_msgs.msg import Bool, String

from ra4_control.kinematics import (JOINT_NAMES, default_geometry_path, load_geometry,
                                    tool_point)
from ra4_thermal.object_poses import ObjectPoseTracker
from ra4_thermal.thermal_core import SensorModel, load_gripper, load_scene


class VirtualThermoSensor(Node):

    def __init__(self):
        super().__init__('virtual_thermo_sensor', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        scene_file = str(self.declare_parameter('scene_file', '').value)
        if not scene_file:
            raise ValueError('scene_file parametresi gerekli')
        self.scene = load_scene(scene_file)
        self.tracker = ObjectPoseTracker(self.scene.objects)
        self.model = SensorModel(
            detection_range=float(self.declare_parameter('detection_range', 0.12).value),
            decay_length=float(self.declare_parameter('decay_length', 0.06).value),
            noise_std=float(self.declare_parameter('noise_std', 1.0).value))
        rate = float(self.declare_parameter('rate_hz', 20.0).value)
        if not 1.0 <= rate <= 200.0:
            raise ValueError('rate_hz 1..200 olmali')
        seed = int(self.declare_parameter('seed', -1).value)
        self.rng = random.Random(None if seed < 0 else seed)
        self.frame_id = str(self.declare_parameter('frame_id', 'thermo_sensor_link').value)

        self.geom = load_geometry()
        self.sensor_offset = load_gripper(default_geometry_path()).palm_length
        self.q: np.ndarray | None = None
        self.create_subscription(JointState, '/joint_states', self._on_js, qos_profile_sensor_data)
        self.create_subscription(String, '/ra4/thermal/object_pose',
                                 lambda m: self.tracker.update_from_json(m.data), 50)
        self.pub_t = self.create_publisher(Temperature, '/ra4/ee_temperature', 10)
        self.pub_valid = self.create_publisher(Bool, '/ra4/ee_temperature/valid', 10)
        self.create_timer(1.0 / rate, self._tick)
        self.get_logger().info(
            f"Sanal sicaklik sensoru hazir: senaryo='{self.scene.name}', "
            f'{len(self.scene.objects)} nesne, menzil={self.model.detection_range:.2f} m, '
            f'lambda={self.model.decay_length:.3f} m, sigma={self.model.noise_std:.2f} C')

    def _on_js(self, msg: JointState):
        index = {n: i for i, n in enumerate(msg.name)}
        if all(n in index for n in JOINT_NAMES) and len(msg.position) >= len(msg.name):
            self.q = np.array([msg.position[index[n]] for n in JOINT_NAMES])

    def _tick(self):
        if self.q is None:
            return
        p = tool_point(self.q, self.geom, self.sensor_offset)
        value = self.model.measure(p, self.tracker.objects, self.scene.ambient, self.rng)
        msg = Temperature()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        if value is None:
            msg.temperature = math.nan
            msg.variance = 0.0            # 0 = bilinmiyor (gecersiz olcum)
        else:
            msg.temperature = float(value)
            msg.variance = float(self.model.noise_std ** 2)
        self.pub_t.publish(msg)
        self.pub_valid.publish(Bool(data=value is not None))


def main(args=None):
    rclpy.init(args=args)
    node = VirtualThermoSensor()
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
