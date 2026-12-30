"""vehicle/ultrasonic + parking/odom(라이다 오도메트리) -> parking/preview_cmd (실차 모터와 미연결).

auto/enable 이 켜진 순간의 위치를 원점으로 삼아 처음부터 시작한다.
라이다 위치가 odom_timeout_s 넘게 끊기면 속도표 추정으로 이어 간다.
"""
from dataclasses import fields
import math
import time
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Int32MultiArray, String, Float32MultiArray
from cle53_driving.rosutil import CMD_QOS, declare_all

from .core.gap import GapParams
from .core.geometry import CarGeometry
from .core.odometry import relative_pose
from .core.parking_fsm import ParkingFSM, ParkingParams


class ParkingNode(Node):
    def __init__(self):
        super().__init__('parking_node')
        groups = {'car': CarGeometry, 'parking': ParkingParams, 'gap': GapParams}
        d = {f'{g}.{f.name}': f.default for g, cls in groups.items() for f in fields(cls)}
        d['rate_hz'], d['us_timeout_s'], d['odom_timeout_s'] = 20.0, 0.4, 0.4
        get = declare_all(self, d)
        built = {g: cls(**{f.name: type(f.default)(get(f'{g}.{f.name}')) for f in fields(cls)})
                 for g, cls in groups.items()}
        self.fsm = ParkingFSM(built['car'], built['parking'], built['gap'])
        self.us_timeout = float(get('us_timeout_s'))
        self.odom_timeout = float(get('odom_timeout_s'))
        self.pose, self.pose_t, self.origin = None, 0.0, None
        self.lidar_ok = None
        self.us, self.us_t = [None] * 6, 0.0
        self.enabled = False
        self.last_state = ''
        self.pub = self.create_publisher(Int32MultiArray, 'parking/preview_cmd', CMD_QOS)
        self.front, self.front_t = None, 0.0
        self.create_subscription(Float32MultiArray, 'perception/obstacles', self.on_obstacles, 10)
        self.pub_state = self.create_publisher(String, 'parking/state', 10)
        self.create_subscription(Int32MultiArray, 'vehicle/ultrasonic', self.on_us, 10)
        self.create_subscription(Odometry, 'parking/odom', self.on_odom, 10)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)
        self.dt = 1.0 / float(get('rate_hz'))
        self.create_timer(self.dt, self.tick)

    def on_obstacles(self, msg):
        if len(msg.data) >= 1 and math.isfinite(msg.data[0]) and msg.data[0] > 0:
            self.front, self.front_t = float(msg.data[0]), time.monotonic()

    def on_us(self, msg):
        if len(msg.data) == 6:
            self.us = [v / 100.0 if v > 0 else None for v in msg.data]
            self.us_t = time.monotonic()

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if all(math.isfinite(v) for v in (p.x, p.y, yaw)):
            self.pose, self.pose_t = (p.x, p.y, yaw), time.monotonic()

    def lidar_pose(self):
        """출발 위치 기준 라이다 위치. 끊겼거나 출발 때 없었으면 None."""
        fresh = self.pose is not None and time.monotonic() - self.pose_t < self.odom_timeout
        ok = fresh and self.origin is not None
        if ok != self.lidar_ok:
            self.get_logger().info('위치 추정: ' + ('라이다' if ok else '미리보기 정지(라이다 오도메트리 없음)'))
            self.lidar_ok = ok
        return relative_pose(self.origin, self.pose) if ok else None

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.fsm.reset()
            fresh = self.pose is not None and time.monotonic() - self.pose_t < self.odom_timeout
            self.origin = self.pose if fresh else None
        self.enabled = msg.data

    def tick(self):
        steer, pwm = 0, 0
        if self.enabled and time.monotonic() - self.us_t < self.us_timeout and time.monotonic() - self.front_t < self.us_timeout:   # 센서가 끊기면 정지
            pose = self.lidar_pose()
            if pose is not None:
                steer, pwm = self.fsm.step(self.us, self.dt, pose, self.front)
        self.pub.publish(Int32MultiArray(data=[steer, pwm, pwm]))    # 좌우 항상 같은 값(차동 금지)
        self.pub_state.publish(String(data=self.fsm.state))
        if self.fsm.state != self.last_state:
            o = self.fsm.odom
            self.get_logger().info(f'주차 단계 {self.fsm.state}  x={o.x:.2f} y={o.y:.2f} yaw={o.yaw:.2f}')
            self.last_state = self.fsm.state


def main():
    rclpy.init()
    node = ParkingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
