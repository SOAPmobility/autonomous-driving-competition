"""키보드 조종 + 자율주행 시작/정지 스위치 (터미널에서 실행).

  w / s : 속도 +/- (한 번에 speed_step)
  a / d : 조향 왼쪽 / 오른쪽 (한 번에 steer_step)
  x     : 조향 가운데
  space : 즉시 정지 (자율주행도 꺼짐)
  m     : 자율주행 켜기/끄기  ← 대회 출발 키
  r     : 영상 녹화 켜기/끄기 (recorder_node)
  q     : 종료

ros2 run 으로 '같은 터미널'에서 실행해야 키 입력이 들어갑니다(launch 파일에 넣지 마세요).
"""
import sys
import select
import termios
import tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Bool

from .rosutil import CMD_QOS, declare_all

HELP = __doc__.split('\n\n')[1]


class TeleopKeyNode(Node):
    def __init__(self):
        super().__init__('teleop_key_node')
        get = declare_all(self, {
            'speed_step': 10,
            'steer_step': 10,
            'max_pwm': 150,
            'rate_hz': 20.0,
        })
        self.speed_step, self.steer_step = int(get('speed_step')), int(get('steer_step'))
        self.max_pwm = int(get('max_pwm'))
        self.speed = 0
        self.steer = 0
        self.auto = False
        self.rec = False
        self.pub = self.create_publisher(Int32MultiArray, 'cmd/manual', CMD_QOS)
        self.pub_auto = self.create_publisher(Bool, 'auto/enable', 10)
        self.pub_rec = self.create_publisher(Bool, 'record/enable', 10)
        self.create_timer(1.0 / float(get('rate_hz')), self.tick)

    def key(self, k):
        if k == 'w':
            self.speed = min(self.max_pwm, self.speed + self.speed_step)
        elif k == 's':
            self.speed = max(-self.max_pwm, self.speed - self.speed_step)
        elif k == 'a':
            self.steer = max(-100, self.steer - self.steer_step)
        elif k == 'd':
            self.steer = min(100, self.steer + self.steer_step)
        elif k == 'x':
            self.steer = 0
        elif k == ' ':
            self.speed, self.steer, self.auto = 0, 0, False
        elif k == 'm':
            self.auto = not self.auto
            self.speed = 0
        elif k == 'r':
            self.rec = not self.rec
        else:
            return
        mode = '자율' if self.auto else '수동'
        sys.stdout.write(
            f'\r[{mode}] 속도 {self.speed:+4d}  조향 {self.steer:+4d}  녹화 {"ON " if self.rec else "OFF"}   '
        )
        sys.stdout.flush()

    def tick(self):
        self.pub.publish(Int32MultiArray(data=[self.steer, self.speed, self.speed]))
        self.pub_auto.publish(Bool(data=self.auto))
        self.pub_rec.publish(Bool(data=self.rec))


def main():
    rclpy.init()
    node = TeleopKeyNode()
    old = termios.tcgetattr(sys.stdin)
    print(HELP)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if select.select([sys.stdin], [], [], 0)[0]:
                k = sys.stdin.read(1).lower()
                if k == 'q':
                    break
                node.key(k)
    except KeyboardInterrupt:
        pass
    finally:
        node.speed, node.steer, node.auto = 0, 0, False
        for _ in range(3):
            node.tick()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        node.destroy_node()
        rclpy.try_shutdown()
        print()
