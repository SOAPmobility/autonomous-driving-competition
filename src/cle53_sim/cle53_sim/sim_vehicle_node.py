"""아두이노와 serial_bridge 를 대신하는 노드: 우리 명령 -> Gazebo 차, Gazebo 센서 -> 우리 토픽.

실차와 같은 약속을 지킨다: 0.3초 워치독, 조향이 끝에서 끝까지 가는 시간, PWM-속도표.
"""
import copy
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32MultiArray
from cle53_driving.rosutil import CMD_QOS, SENSOR_QOS, declare_all

from .core.world import MAX_STEER, SCALE


class SimVehicleNode(Node):
    def __init__(self):
        super().__init__('sim_vehicle_node')
        get = declare_all(self, {'speed_per_pwm': 0.004, 'pwm_deadband': 40, 'steer_settle_s': 0.8, 'max_pwm': 200,
                                 'auto_start_s': 0.0})
        self.k, self.db = float(get('speed_per_pwm')), float(get('pwm_deadband'))
        self.settle, self.max_pwm = float(get('steer_settle_s')), int(get('max_pwm'))
        self.auto_start = float(get('auto_start_s'))       # 0 보다 크면 키보드 없이 이 시간 뒤 출발(자동 시험용)
        self.cmd = {'auto': ((0, 0, 0), 0.0), 'manual': ((0, 0, 0), 0.0)}
        self.auto = False
        self.steer = 0.0
        self.dt = 0.02
        self.t0 = time.monotonic()
        self.pub = self.create_publisher(Twist, '/cmd_vel', 1)
        self.pub_scan = self.create_publisher(LaserScan, 'scan', SENSOR_QOS)
        self.pub_us = self.create_publisher(Int32MultiArray, 'vehicle/ultrasonic', 10)
        self.pub_enable = self.create_publisher(Bool, 'auto/enable', 10)
        self.create_subscription(Int32MultiArray, 'cmd/auto', lambda m: self.put('auto', m), CMD_QOS)
        self.create_subscription(Int32MultiArray, 'cmd/manual', lambda m: self.put('manual', m), CMD_QOS)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)
        self.create_subscription(LaserScan, '/sim/scan', self.on_scan, SENSOR_QOS)
        self.create_timer(self.dt, self.tick)
        self.create_timer(0.1, self.slow_tick)

    def put(self, key, msg):
        if len(msg.data) == 3:
            self.cmd[key] = (tuple(msg.data), time.monotonic())

    def on_enable(self, msg):
        self.auto = msg.data

    def on_scan(self, msg):
        out = copy.copy(msg)
        out.ranges = [r / SCALE for r in msg.ranges]
        out.range_min, out.range_max = msg.range_min / SCALE, msg.range_max / SCALE
        self.pub_scan.publish(out)

    def slow_tick(self):
        self.pub_us.publish(Int32MultiArray(data=[-1] * 6))        # 교육용 차에는 초음파가 없음
        if self.auto_start > 0:
            self.pub_enable.publish(Bool(data=time.monotonic() - self.t0 > self.auto_start))

    def tick(self):
        (steer, left, right), t = self.cmd['auto' if self.auto else 'manual']
        if time.monotonic() - t > 0.3:
            left = right = 0
        step = 200.0 / self.settle * self.dt
        self.steer += max(-step, min(step, max(-100, min(100, steer)) - self.steer))
        pwm = max(-self.max_pwm, min(self.max_pwm, (left + right) / 2))
        v = max(0.0, abs(pwm) - self.db) * self.k * SCALE
        out = Twist()
        out.linear.x = math.copysign(v, pwm)
        out.angular.z = -self.steer / 100.0 * MAX_STEER
        self.pub.publish(out)


def main():
    rclpy.init()
    node = SimVehicleNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
