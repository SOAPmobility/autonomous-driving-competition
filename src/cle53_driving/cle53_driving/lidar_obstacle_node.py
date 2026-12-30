"""라이다 장애물 감지 노드 (sllidar_ros2 /scan 기반).

입력
- /scan (sensor_msgs/LaserScan)
- planning/target_lane (std_msgs/Float32MultiArray): 가려는 차로 중심선 [a, b, c] (없으면 직진으로 봄)
출력
- perception/obstacles (std_msgs/Float32MultiArray):
    [front_min_m, left_min_m, right_min_m, emergency_stop(0/1),
     path_dist_m, left_lane_blocked(0/1), right_lane_blocked(0/1)]
    회피 방향은 차선 종류까지 알아야 하므로 여기서 정하지 않고 판단 노드가 정한다.

좌표 약속 (angle_offset_deg 보정 후):
- 0° = 차 정면, +각도 = 왼쪽(CCW), -각도 = 오른쪽(CW)
- 라이다가 반대로 달려 있으면 params.yaml 에서 angle_offset_deg: 180.0 으로 조정
- 자기 차체(기둥·후드)에 가리는 구간은 blind_angles_deg: [lo1, hi1, lo2, hi2, ...] 로 제외
"""
from dataclasses import asdict
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

from .core.obstacles import ObstacleParams, process_scan
from .rosutil import SENSOR_QOS, declare_all


class LidarObstacleNode(Node):
    def __init__(self):
        super().__init__('lidar_obstacle_node')
        defaults = asdict(ObstacleParams())
        get = declare_all(self, {'scan_topic': '/scan', 'log_every': 20, 'path_timeout_s': 0.5, **defaults})
        self.p = ObstacleParams(**{
            k: list(get(k)) if isinstance(v, list) else type(v)(get(k)) for k, v in defaults.items()
        })
        self.log_every = int(get('log_every'))
        self.path_timeout = float(get('path_timeout_s'))
        self.path = None
        self.path_t = 0.0
        self.count = 0

        self.pub = self.create_publisher(Float32MultiArray, 'perception/obstacles', 10)
        self.create_subscription(LaserScan, get('scan_topic'), self.on_scan, SENSOR_QOS)
        self.create_subscription(Float32MultiArray, 'planning/target_lane', self.on_path, 10)
        self.get_logger().info(
            f'라이다 장애물 감지 시작: topic={get("scan_topic")}, '
            f'offset={self.p.angle_offset_deg}°, stop={self.p.stop_dist_m}m'
        )

    def on_path(self, msg):
        if len(msg.data) >= 3:
            self.path = list(msg.data[:3])
            self.path_t = time.monotonic()

    def on_scan(self, msg):
        path = self.path if time.monotonic() - self.path_t < self.path_timeout else None
        o = process_scan(msg.ranges, msg.angle_min, msg.angle_increment,
                         msg.range_min, msg.range_max, self.p, path)
        out = Float32MultiArray()
        out.data = [o.front, o.left, o.right, float(o.emergency),
                    o.path, float(o.left_blocked), float(o.right_blocked)]
        self.pub.publish(out)

        self.count += 1
        if self.log_every > 0 and self.count % self.log_every == 0:
            self.get_logger().info(
                f'LiDAR 전방:{o.front:.2f}m 좌:{o.left:.2f}m 우:{o.right:.2f}m '
                f'긴급정지:{int(o.emergency)} 내차로:{o.path:.2f}m '
                f'옆차로막힘 좌:{int(o.left_blocked)} 우:{int(o.right_blocked)}'
            )


def main():
    rclpy.init()
    node = LidarObstacleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
