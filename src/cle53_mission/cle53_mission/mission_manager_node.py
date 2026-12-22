"""cmd/lane, cmd/parking 가운데 경기 모드에 맞는 것을 골라 cmd/auto 로 보낸다.

cmd/auto 를 모터로 보낼지는 v0.1 serial_bridge_node 가 auto/enable(키보드 m)로 정한다.
"""
from dataclasses import fields
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Int32MultiArray
from cle53_driving.rosutil import CMD_QOS, declare_all
from cle53_interfaces.msg import MissionState, ObstacleArray, TrafficLight

from .core.mission_fsm import nearest_in_path, Inputs, MissionFSM, MissionParams, UNKNOWN


class MissionManagerNode(Node):
    def __init__(self):
        super().__init__('mission_manager_node')
        d = {f.name: f.default for f in fields(MissionParams)}
        d.update({'mode': 'tournament', 'rate_hz': 20.0, 'timeout_s': 0.3, 'path_half_width': 0.30, 'unmeasured': '',
                  'control.min_turn_radius': 1.40, 'control.bumper_to_rear_axle': 1.00})
        get = declare_all(self, d)
        self.fsm = MissionFSM(get('mode'), MissionParams(**{f.name: type(f.default)(get(f.name))
                                                            for f in fields(MissionParams)}))
        self.timeout, self.half = float(get('timeout_s')), float(get('path_half_width'))
        self.r_min, self.b2r = float(get('control.min_turn_radius')), float(get('control.bumper_to_rear_axle'))
        self.data = {}             # 이름 -> (값, 받은 시각)
        self.enabled = False
        self.last_state = ''
        self.pub = self.create_publisher(Int32MultiArray, 'cmd/auto', CMD_QOS)
        self.pub_state = self.create_publisher(MissionState, 'mission/state', 10)
        self.create_subscription(Int32MultiArray, 'cmd/lane', lambda m: self.put('lane', tuple(m.data)), CMD_QOS)
        self.create_subscription(Int32MultiArray, 'cmd/parking', lambda m: self.put('parking', tuple(m.data)), CMD_QOS)
        self.create_subscription(Float32, 'plan/speed_scale', lambda m: self.put('scale', m.data), 10)
        self.create_subscription(TrafficLight, 'perception/traffic_light', lambda m: self.put('light', m.state), 10)
        self.create_subscription(Float32, 'perception/stop_line',
                                 lambda m: self.put('stop', m.data if m.data >= 0 else None), 10)
        self.create_subscription(ObstacleArray, 'perception/obstacles', self.on_obs, 10)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)
        self.dt = 1.0 / float(get('rate_hz'))
        self.create_timer(self.dt, self.tick)
        self.get_logger().info(f'경기 모드: {self.fsm.mode}')
        if get('unmeasured'):
            self.get_logger().warn('아직 임시값인 항목(calibration/vehicle.yaml): ' + get('unmeasured'))

    def put(self, key, value):
        self.data[key] = (value, time.monotonic())

    def get_fresh(self, key, default):
        """오래된 값은 쓰지 않는다(노드가 죽었을 때 마지막 명령이 계속 나가는 것 방지)."""
        v, t = self.data.get(key, (default, 0.0))
        return v if time.monotonic() - t < self.timeout else default

    def on_obs(self, msg):
        steer = self.get_fresh('lane', (0, 0, 0))[0]
        pts = [q for o in msg.obstacles for q in zip(o.xs, o.ys)]
        self.put('front', nearest_in_path(pts, steer, self.half, self.r_min, self.b2r))

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.fsm.reset()
        self.enabled = msg.data

    def tick(self):
        cmd = (0, 0, 0)
        if self.enabled:
            cmd = self.fsm.step(Inputs(
                lane_cmd=self.get_fresh('lane', (0, 0, 0)), parking_cmd=self.get_fresh('parking', (0, 0, 0)),
                speed_scale=self.get_fresh('scale', 1.0), light=self.get_fresh('light', UNKNOWN),
                stop_line=self.get_fresh('stop', None), front_obstacle=self.get_fresh('front', None)), self.dt)
        self.pub.publish(Int32MultiArray(data=[int(v) for v in cmd]))
        st = MissionState(mode=self.fsm.mode, state=self.fsm.state, detail=f'cmd={list(cmd)}')
        st.header.stamp = self.get_clock().now().to_msg()
        self.pub_state.publish(st)
        if self.fsm.state != self.last_state:
            self.get_logger().info(f'미션 단계 {self.last_state or "-"} -> {self.fsm.state}')
            self.last_state = self.fsm.state


def main():
    rclpy.init()
    node = MissionManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
