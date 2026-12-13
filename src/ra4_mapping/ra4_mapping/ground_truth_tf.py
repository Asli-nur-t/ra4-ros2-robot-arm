"""Gercek pozdan TF: map -> base_link (RViz'de robot ve lazer haritanin ustunde gorunsun).

Haritalama dugumu TF kullanmaz (pozu dogrudan /ground_truth/odom'dan alir); bu dugum yalnizca
gorsellestirme icindir.
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.parameter import Parameter
from tf2_ros import TransformBroadcaster


class GroundTruthTf(Node):
    def __init__(self):
        super().__init__('ground_truth_tf', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)
        self.base_frame = str(self.declare_parameter('base_frame', 'base_link').value)
        # OdometryPublisher 2B kipte z=0 verir; base_link teker ekseninde (yerden yaricap kadar)
        self.base_height = float(self.declare_parameter('base_height', 0.05).value)
        self.br = TransformBroadcaster(self)
        self.create_subscription(Odometry, '/ground_truth/odom', self._on_odom, 50)

    def _on_odom(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.base_frame
        p = msg.pose.pose
        t.transform.translation.x = p.position.x
        t.transform.translation.y = p.position.y
        t.transform.translation.z = max(p.position.z, self.base_height)
        t.transform.rotation = p.orientation
        self.br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruthTf()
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
