"""차로 따라가기 노드: lane/center -> cmd/auto (std_msgs/Int32MultiArray [steer, left, right]).

auto/enable 이 True 일 때만 계산을 진행합니다(꺼져 있으면 0을 보내고 상태를 초기화).
실제로 모터에 어떤 명령이 갈지는 serial_bridge_node 가 auto/enable 을 보고 고릅니다.
"""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32MultiArray, Bool

from .rosutil import CMD_QOS, declare_all
from .core.config import control_defaults, build_dataclass
from .core.control import PurePursuit, ControlParams
from .core.lane import LaneEstimate


class LaneFollowerNode(Node):
    def __init__(self):
        super().__init__('lane_follower_node')
        defaults = {'rate_hz': 20.0, 'lane_timeout_s': 0.3, 'log_every': 10}
        defaults.update(control_defaults())
        get = declare_all(self, defaults)
        self.ctrl = PurePursuit(build_dataclass(ControlParams, 'control', get))
        self.timeout = float(get('lane_timeout_s'))
        self.log_every = int(get('log_every'))
        self.lane = None
        self.lane_t = 0.0
        self.enabled = False
        self.n = 0
        self.pub = self.create_publisher(Int32MultiArray, 'cmd/auto', CMD_QOS)
        self.create_subscription(Float32MultiArray, 'lane/center', self.on_lane, 10)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)
        self.dt = 1.0 / float(get('rate_hz'))
        self.create_timer(self.dt, self.tick)
        p = self.ctrl.p
        self.get_logger().info(f'퓨어 퍼슈트: 축간 {p.wheelbase}m, 최대조향 {np.degrees(self.ctrl.max_steer_rad):.1f}°, '
                               f'목표점 {p.lookahead}m, 기본 PWM {p.base_pwm}')

    def on_lane(self, msg):
        d = list(msg.data)
        if len(d) < 7:
            return
        est = LaneEstimate(ok=d[0] > 0, confidence=d[0], center_poly=np.array(d[4:7]),
                           y_lo=d[2], y_hi=d[3], source='crosswalk' if d[1] > 0.5 else 'msg')
        self.lane, self.lane_t = est, time.monotonic()

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.ctrl.reset()
            self.get_logger().info('자율주행 시작')
        elif not msg.data and self.enabled:
            self.get_logger().info('자율주행 정지')
        self.enabled = msg.data

    def tick(self):
        out = Int32MultiArray()
        if not self.enabled:
            out.data = [0, 0, 0]
            self.pub.publish(out)
            return
        lane = self.lane if (time.monotonic() - self.lane_t) < self.timeout else None
        s, l, r = self.ctrl.update(lane, self.dt)
        out.data = [s, l, r]
        self.pub.publish(out)
        self.n += 1
        if self.log_every > 0 and self.n % self.log_every == 0:
            dbg = self.ctrl.last_debug
            if 'lost' in dbg:
                self.get_logger().info(f'차선 놓침 {dbg["lost"]:.1f}s  steer={s} pwm={l}')
            else:
                self.get_logger().info(f'목표 x={dbg["x"]:+.2f}m @{dbg["la"]:.2f}m  곡률={dbg["k"]:+.2f}  steer={s} pwm={l}')


def main():
    rclpy.init()
    node = LaneFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
