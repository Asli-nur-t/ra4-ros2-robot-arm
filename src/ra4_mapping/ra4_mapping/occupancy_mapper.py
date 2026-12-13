"""Haritalama dugumu: /scan + bilinen poz (/ground_truth/odom) -> /map (nav_msgs/OccupancyGrid).

Kendi yazdigimiz log-odds doluluk izgarasi (grid_mapping.py); slam_toolbox, Cartographer vb.
kullanilmaz. Lazerin govdeye gore konumu config/rover.yaml'dan okunur (URDF ile ayni kaynak).

Poz eslestirme: her taramanin zaman damgasindaki robot pozu, tampondaki iki komsu gercek poz
arasinda dogrusal ara degerlenir (yaw icin en kisa aci farki). pose_tolerance icinde poz yoksa
tarama atlanir ve sayilir: yanlis pozla isaretlenen hucre haritayi bozar (fail-closed).

Yayinlar:  /map (latched: transient_local), /mapping/stats (JSON)
Abonelik: /scan, /ground_truth/odom
"""
from __future__ import annotations

import json
import math
import os
import time
from collections import deque

import rclpy
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from ra4_mapping.grid_mapping import (LogOddsGrid, MapperParams, PoseBuffer,
                                      load_laser_offset, sensor_pose, stamp_to_sec,
                                      yaw_from_quaternion)

MAP_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)


class OccupancyMapper(Node):
    def __init__(self):
        super().__init__('occupancy_mapper', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        defaults = MapperParams()
        values = {}
        for name in MapperParams.__dataclass_fields__:
            values[name] = self.declare_parameter(name, getattr(defaults, name)).value
        self.params = MapperParams.from_dict(values)
        self.grid = LogOddsGrid(self.params)
        share = get_package_share_directory('ra4_mapping')
        rover = str(self.declare_parameter('rover_config',
                                           os.path.join(share, 'config', 'rover.yaml')).value)
        self.laser = load_laser_offset(rover)
        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)
        self.tolerance = float(self.declare_parameter('pose_tolerance', 0.1).value)
        period = float(self.declare_parameter('publish_period', 1.0).value)
        if not (0.0 < self.tolerance <= 1.0 and 0.1 <= period <= 30.0):
            raise ValueError('pose_tolerance (0, 1] s, publish_period [0.1, 30] s olmali')
        self.poses = PoseBuffer()
        self.no_pose = 0
        self.proc_time = deque(maxlen=100)
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_odom, 50)
        self.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.pub_map = self.create_publisher(OccupancyGrid, '/map', MAP_QOS)
        self.pub_stats = self.create_publisher(String, '/mapping/stats', 10)
        self.create_timer(period, self._publish)
        self._last_log = 0.0
        p = self.params
        self.get_logger().info(
            f'Harita {self.grid.nx}x{self.grid.ny} hucre, {p.resolution} m; l_occ={p.l_occ} '
            f'l_free={p.l_free} kirpma=[{p.l_min}, {p.l_max}] menzil={p.range_limit} m; '
            f'lazer ofseti={self.laser}')

    def _on_odom(self, msg: Odometry):
        q = msg.pose.pose.orientation
        self.poses.add(stamp_to_sec(msg.header.stamp), msg.pose.pose.position.x,
                       msg.pose.pose.position.y, yaw_from_quaternion(q))

    def _on_scan(self, msg: LaserScan):
        t = stamp_to_sec(msg.header.stamp)
        pose = self.poses.at(t, self.tolerance)
        if pose is None:
            self.no_pose += 1
            now = time.monotonic()
            if now - self._last_log > 5.0:
                self._last_log = now
                self.get_logger().warning(
                    f'Tarama icin poz yok (toplam {self.no_pose}); /ground_truth/odom geliyor mu?')
            return
        if len(msg.ranges) > 10000 or not math.isfinite(msg.angle_increment):
            return
        t0 = time.perf_counter()
        sx, sy, syaw = sensor_pose(*pose, *self.laser)
        self.grid.update(sx, sy, syaw, msg.ranges, msg.angle_min, msg.angle_increment,
                         msg.range_min, msg.range_max)
        self.proc_time.append(time.perf_counter() - t0)

    def _publish(self):
        g, p = self.grid, self.params
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(p.resolution)
        msg.info.width, msg.info.height = g.nx, g.ny
        msg.info.origin.position.x = float(p.origin_x)
        msg.info.origin.position.y = float(p.origin_y)
        msg.info.origin.orientation.w = 1.0
        msg.data = g.occupancy().reshape(-1).tolist()
        self.pub_map.publish(msg)
        stats = g.stats()
        stats['no_pose'] = self.no_pose
        if self.proc_time:
            stats['ms_per_scan'] = round(1000.0 * sum(self.proc_time) / len(self.proc_time), 2)
        self.pub_stats.publish(String(data=json.dumps(stats)))


def main(args=None):
    rclpy.init(args=args)
    node = OccupancyMapper()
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
