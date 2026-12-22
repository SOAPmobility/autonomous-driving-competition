"""scan (LaserScan) -> perception/obstacles (ObstacleArray). 어느 차로에 있는지는 lane_planner 가 판단."""
from dataclasses import fields
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from cle53_driving.rosutil import SENSOR_QOS, declare_all
from cle53_interfaces.msg import Obstacle, ObstacleArray

from .core.obstacles import LidarParams, cluster, scan_to_points


class ObstacleDetectorNode(Node):
    def __init__(self):
        super().__init__('obstacle_detector_node')
        get = declare_all(self, {f.name: f.default for f in fields(LidarParams)})
        self.p = LidarParams(**{f.name: type(f.default)(get(f.name)) for f in fields(LidarParams)})
        self.pub = self.create_publisher(ObstacleArray, 'perception/obstacles', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, SENSOR_QOS)

    def on_scan(self, msg):
        pts = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment, self.p, max(0.05, msg.range_min))
        out = ObstacleArray(header=msg.header)
        out.obstacles = [Obstacle(x_min=c.x_min, x_max=c.x_max, y_min=c.y_min, y_max=c.y_max, points=c.points, xs=c.xs, ys=c.ys)
                         for c in cluster(pts, self.p)]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = ObstacleDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
