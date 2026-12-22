"""vehicle/ultrasonic -> cmd/parking. auto/enable 이 켜지면 처음부터 시작한다."""
from dataclasses import fields
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Int32MultiArray, String
from cle53_driving.rosutil import CMD_QOS, declare_all

from .core.gap import GapParams
from .core.geometry import CarGeometry
from .core.parking_fsm import ParkingFSM, ParkingParams


class ParkingNode(Node):
    def __init__(self):
        super().__init__('parking_node')
        groups = {'car': CarGeometry, 'parking': ParkingParams, 'gap': GapParams}
        d = {f'{g}.{f.name}': f.default for g, cls in groups.items() for f in fields(cls)}
        d['rate_hz'], d['us_timeout_s'] = 20.0, 0.4
        get = declare_all(self, d)
        built = {g: cls(**{f.name: type(f.default)(get(f'{g}.{f.name}')) for f in fields(cls)})
                 for g, cls in groups.items()}
        self.fsm = ParkingFSM(built['car'], built['parking'], built['gap'])
        self.us_timeout = float(get('us_timeout_s'))
        self.us, self.us_t = [None] * 6, 0.0
        self.enabled = False
        self.last_state = ''
        self.pub = self.create_publisher(Int32MultiArray, 'cmd/parking', CMD_QOS)
        self.pub_state = self.create_publisher(String, 'parking/state', 10)
        self.create_subscription(Int32MultiArray, 'vehicle/ultrasonic', self.on_us, 10)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)
        self.dt = 1.0 / float(get('rate_hz'))
        self.create_timer(self.dt, self.tick)

    def on_us(self, msg):
        if len(msg.data) == 6:
            self.us = [v / 100.0 if v > 0 else None for v in msg.data]
            self.us_t = time.monotonic()

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.fsm.reset()
        self.enabled = msg.data

    def tick(self):
        steer, pwm = 0, 0
        if self.enabled and time.monotonic() - self.us_t < self.us_timeout:   # 센서가 끊기면 정지
            steer, pwm = self.fsm.step(self.us, self.dt)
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
