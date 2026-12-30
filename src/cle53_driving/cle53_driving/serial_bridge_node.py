"""단일 모터 명령 선택기. 안전조건 실패 시 X (펌웨어 전체 PWM 즉시 0)."""
import threading
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32MultiArray, Int32, Bool, String
from .rosutil import CMD_QOS, SENSOR_QOS, declare_all
from .core import protocol as P
from .core.interlock import forward_clearance, motion_reason


class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')
        get = declare_all(self, {
            'port': '/dev/ttyACM0', 'baud': 115200, 'rate_hz': 30.0,
            'cmd_timeout_s': 0.3, 'auto_timeout_s': 0.5, 'max_pwm': 90,
            'invert_steer': False, 'motion_enable': False, 'calibration_verified': False,
            'state_timeout_s': 0.4, 'scan_timeout_s': 0.5, 'lidar_offset_deg': 0.0,
            'front_sector_deg': 40.0, 'front_stop_m': 0.65, 'rear_stop_cm': 30,
            'side_stop_cm': 15,
        })
        self.port, self.baud = get('port'), int(get('baud'))
        self.timeout, self.mode_timeout = float(get('cmd_timeout_s')), float(get('auto_timeout_s'))
        self.max_pwm = max(0, min(90, int(get('max_pwm'))))  # 첫 통합 시험용 상한
        self.invert_steer = bool(get('invert_steer'))
        self.motion_enable = bool(get('motion_enable'))
        self.calibration_verified = bool(get('calibration_verified'))
        self.state_timeout, self.scan_timeout = float(get('state_timeout_s')), float(get('scan_timeout_s'))
        self.offset, self.sector = float(get('lidar_offset_deg')), float(get('front_sector_deg'))
        self.front_stop, self.rear_stop, self.side_stop = float(get('front_stop_m')), int(get('rear_stop_cm')), int(get('side_stop_cm'))
        self.ser = None
        self.next_try = 0.0
        self.lock = threading.Lock()
        self.cmd = {'manual': ([0, 0, 0], 0.0), 'auto': ([0, 0, 0], 0.0)}
        self.mode, self.mode_t = False, 0.0
        self.latched = True   # 처음에는 수동 상태 + 중립 명령을 반드시 받아야 함
        self.state = None
        self.state_t = 0.0
        self.front = None
        self.scan_t = 0.0
        self.last_reason = None
        self.running = True
        self.create_subscription(Int32MultiArray, 'cmd/manual', lambda m: self.on_cmd('manual', m), CMD_QOS)
        self.create_subscription(Int32MultiArray, 'cmd/auto', lambda m: self.on_cmd('auto', m), CMD_QOS)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, CMD_QOS)
        self.create_subscription(LaserScan, '/scan', self.on_scan, SENSOR_QOS)
        self.pub_us = self.create_publisher(Int32MultiArray, 'vehicle/ultrasonic', 10)
        self.pub_pot = self.create_publisher(Int32, 'vehicle/steer_pot', 10)
        self.pub_target = self.create_publisher(Int32, 'vehicle/steer_target', 10)
        self.pub_wd = self.create_publisher(Bool, 'vehicle/watchdog', 10)
        self.pub_reason = self.create_publisher(String, 'vehicle/safety_reason', 10)
        self.pub_cmd = self.create_publisher(Int32MultiArray, 'vehicle/applied_cmd', CMD_QOS)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.create_timer(1.0 / float(get('rate_hz')), self.tick)

    def connect(self):
        import serial
        self.next_try = time.monotonic() + 2.0
        s = None
        try:
            s = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=0.05, exclusive=True)
            # Arduino USB 열기 시 부팅 대기. 출발 명령은 모두 폐기.
            time.sleep(2.0)
            s.reset_input_buffer()
            with self.lock:
                self.ser = s
                self.state, self.state_t = None, 0.0
            self.latched = True
            self.cmd = {'manual': ([0, 0, 0], 0.0), 'auto': ([0, 0, 0], 0.0)}
            self.mode_t = 0.0
            self.get_logger().info(f'아두이노 연결: {self.port}; space 후 재시작 필요')
        except Exception as e:
            if s is not None:
                s.close()
            self.get_logger().error(f'아두이노 연결 실패({self.port}): {e}')

    def drop(self, s, why):
        with self.lock:
            if self.ser is not s:
                return
            try:
                s.close()
            except Exception:
                pass
            self.ser, self.state, self.state_t = None, None, 0.0
            self.latched = True
        self.get_logger().error(f'시리얼 끊김: {why}')

    def on_cmd(self, which, msg):
        d = list(msg.data)
        if len(d) == 3 and -100 <= d[0] <= 100 and all(-255 <= v <= 255 for v in d[1:]):
            self.cmd[which] = (d, time.monotonic())
        else:
            self.cmd[which] = ([0, 0, 0], 0.0)
            self.latched = True

    def on_enable(self, msg):
        now = time.monotonic()
        if now - self.mode_t > self.mode_timeout:
            self.latched = True
        if self.mode != bool(msg.data):
            # 모드 변경 전에 받은 자율 명령을 재사용하지 않는다.
            self.cmd['auto'] = ([0, 0, 0], now)
        self.mode, self.mode_t = bool(msg.data), now

    def on_scan(self, msg):
        self.front = forward_clearance(msg.ranges, msg.angle_min, msg.angle_increment,
                                       msg.range_min, msg.range_max, self.offset, self.sector)
        self.scan_t = time.monotonic()

    def tick(self):
        now = time.monotonic()
        with self.lock:
            s, state, state_t = self.ser, self.state, self.state_t
        if s is None:
            self.report('SERIAL_DISCONNECTED', [0, 0, 0])
            if now >= self.next_try:
                self.connect()
            return
        mode_fresh = now - self.mode_t <= self.mode_timeout
        manual, manual_t = self.cmd['manual']
        if mode_fresh and not self.mode and not any(manual) and now - manual_t <= self.timeout:
            self.latched = False
        which = 'auto' if self.mode else 'manual'
        data, stamp = self.cmd[which]
        data = [data[0], max(-self.max_pwm, min(self.max_pwm, data[1])),
                max(-self.max_pwm, min(self.max_pwm, data[2]))]
        reason = ''
        # 시리얼 응답과 키보드 heartbeat가 모두 필요. 수동도 예외 없음.
        if not self.motion_enable or not self.calibration_verified:
            reason = 'PREVIEW_ONLY'
        elif not mode_fresh or now - manual_t > self.timeout:
            reason = 'OPERATOR_HEARTBEAT_LOST'
            self.latched = True
        elif now - stamp > self.timeout:
            reason = 'COMMAND_LOST'
            self.latched = True
        elif self.latched:
            reason = 'RESET_WITH_SPACE'
        else:
            reason = motion_reason(data, state, now - state_t, self.front, now - self.scan_t,
                                   state_timeout=self.state_timeout, scan_timeout=self.scan_timeout,
                                   front_stop=self.front_stop, rear_stop=self.rear_stop, side_stop=self.side_stop)
            if reason:
                self.latched = True
        if self.invert_steer:
            data[0] = -data[0]
        # X는 조향도 정지한다. 기존 C,0,0,0은 조향 중앙으로 구동될 수 있음.
        stop = bool(reason) or not any(data)
        payload = P.encode_stop() if stop else P.encode_drive(*data)
        try:
            with self.lock:
                if self.ser is not s:
                    return
                s.write(payload.encode('ascii'))
        except Exception as e:
            self.drop(s, e)
            return
        self.report(reason or ('IDLE' if stop else 'OK'), [0, 0, 0] if stop else data)

    def report(self, reason, data):
        self.pub_reason.publish(String(data=reason))
        self.pub_cmd.publish(Int32MultiArray(data=data))
        if self.last_reason != reason:
            self.get_logger().info(f'차량 출력: {reason}')
            self.last_reason = reason

    def read_loop(self):
        buf = b''
        previous = None
        while self.running:
            with self.lock:
                s = self.ser
            if s is None:
                time.sleep(0.05)
                continue
            if s is not previous:
                buf, previous = b'', s
            try:
                chunk = s.read(256)
            except Exception as e:
                self.drop(s, e)
                continue
            buf += chunk
            if len(buf) > 2048:
                buf = b''
                continue
            while b'\n' in buf:
                line, buf = buf.split(b'\n', 1)
                st = P.decode_state(line.decode('ascii', errors='replace'))
                if st is None:
                    continue
                with self.lock:
                    if self.ser is not s:
                        continue
                    self.state, self.state_t = st, time.monotonic()
                self.pub_us.publish(Int32MultiArray(data=st.us_cm))
                self.pub_pot.publish(Int32(data=st.pot))
                self.pub_target.publish(Int32(data=st.pot_target))
                self.pub_wd.publish(Bool(data=st.watchdog))

    def stop(self):
        self.running = False
        with self.lock:
            if self.ser:
                try:
                    self.ser.write(P.encode_stop().encode('ascii'))
                finally:
                    self.ser.close()
                    self.ser = None
        self.reader.join(timeout=0.3)


def main():
    rclpy.init()
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.stop()
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
