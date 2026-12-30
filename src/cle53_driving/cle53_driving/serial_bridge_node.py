"""노트북 <-> 아두이노 연결 노드 (명령 선택기 포함).

입력
- cmd/manual (Int32MultiArray [steer, left, right]) : 키보드 조종
- cmd/auto   (Int32MultiArray)                       : 차로 따라가기
- auto/enable (Bool)                                  : True면 cmd/auto, False면 cmd/manual 을 보냄
출력
- vehicle/ultrasonic (Int32MultiArray, cm 6개: 후방대각좌, 후방대각우, 좌측면, 우측면, 후면좌, 후면우)
- vehicle/steer_pot  (Int32)  조향 회전 센서 값
- vehicle/watchdog   (Bool)   아두이노가 명령 끊김으로 멈춘 상태인지

안전: 고른 명령이 cmd_timeout_s 동안 안 오면 0(정지)을 보냅니다.
     이 노드가 죽으면 아두이노가 0.3초 뒤 스스로 멈춥니다.
"""
import threading
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Int32, Bool

from .rosutil import CMD_QOS, declare_all
from .core import protocol as P


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')
        get = declare_all(self, {'port': '/dev/ttyACM0', 'baud': 115200, 'rate_hz': 30.0,
                                 'cmd_timeout_s': 0.3, 'max_pwm': 200, 'invert_steer': False})
        self.port, self.baud = get('port'), int(get('baud'))
        self.timeout = float(get('cmd_timeout_s'))
        self.max_pwm = int(get('max_pwm'))
        self.invert_steer = bool(get('invert_steer'))
        self.ser = None
        self.next_try = 0.0
        self.lock = threading.Lock()
        self.cmd = {'manual': ([0, 0, 0], 0.0), 'auto': ([0, 0, 0], 0.0)}
        self.auto = False
        self.create_subscription(Int32MultiArray, 'cmd/manual', lambda m: self.on_cmd('manual', m), CMD_QOS)
        self.create_subscription(Int32MultiArray, 'cmd/auto', lambda m: self.on_cmd('auto', m), CMD_QOS)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)
        self.pub_us = self.create_publisher(Int32MultiArray, 'vehicle/ultrasonic', 10)
        self.pub_pot = self.create_publisher(Int32, 'vehicle/steer_pot', 10)
        self.pub_wd = self.create_publisher(Bool, 'vehicle/watchdog', 10)
        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.connect()
        self.reader.start()
        self.create_timer(1.0 / float(get('rate_hz')), self.tick)

    # 연결 ----------------------------------------------------------------
    def connect(self):
        import serial
        self.next_try = time.monotonic() + 2.0   # 실패 시 2초마다 재시도
        try:
            s = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=0.05)
            time.sleep(2.0)            # 아두이노는 포트를 열면 재부팅됨 → 부팅 대기
            s.reset_input_buffer()
            with self.lock:
                self.ser = s
            self.get_logger().info(f'아두이노 연결: {self.port}')
        except Exception as e:
            self.get_logger().error(f'아두이노 연결 실패({self.port}): {e}')
            with self.lock:
                self.ser = None

    def drop(self, why):
        self.get_logger().warn(f'시리얼 끊김: {why} → 다시 연결합니다')
        with self.lock:
            try:
                if self.ser:
                    self.ser.close()
            except Exception:
                pass
            self.ser = None

    # 명령 ----------------------------------------------------------------
    def on_cmd(self, which, msg):
        d = list(msg.data)
        if len(d) == 3:
            self.cmd[which] = (d, time.monotonic())

    def on_enable(self, msg):
        self.auto = bool(msg.data)

    def tick(self):
        if self.ser is None:
            if time.monotonic() >= self.next_try:
                self.connect()
            return
        data, t = self.cmd['auto' if self.auto else 'manual']
        if time.monotonic() - t > self.timeout:
            data = [0, 0, 0]
        steer, left, right = data
        if self.invert_steer:
            steer = -steer
        left = max(-self.max_pwm, min(self.max_pwm, left))
        right = max(-self.max_pwm, min(self.max_pwm, right))
        try:
            with self.lock:
                self.ser.write(P.encode_drive(steer, left, right).encode())
        except Exception as e:
            self.drop(e)

    def read_loop(self):
        buf = b''
        while self.running:
            with self.lock:
                s = self.ser
            if s is None:
                time.sleep(0.1)
                continue
            try:
                chunk = s.read(256)
            except Exception as e:
                self.drop(e)
                continue
            if not chunk:
                continue
            buf += chunk
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                st = P.decode_state(line.decode(errors='ignore'))
                if st is None:
                    continue
                self.pub_us.publish(Int32MultiArray(data=st.us_cm))
                self.pub_pot.publish(Int32(data=st.pot))
                self.pub_wd.publish(Bool(data=st.watchdog))

    def stop(self):
        self.running = False
        try:
            with self.lock:
                if self.ser:
                    for _ in range(3):
                        self.ser.write(P.encode_drive(0, 0, 0).encode())
                    self.ser.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
