"""lane/center + perception/obstacles -> lane/target + plan/speed_scale.

lane/target 은 lane/center 와 형식이 같아서 v0.1 lane_follower_node 가 고치지 않고도 따라간다.
"""
from dataclasses import fields
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32MultiArray
from cle53_driving.rosutil import declare_all
from cle53_driving.core.lane import offset_poly
from cle53_interfaces.msg import ObstacleArray

from .core.lane_planner import LanePlanner, PlannerParams


class LanePlannerNode(Node):
    def __init__(self):
        super().__init__('lane_planner_node')
        d = {f.name: f.default for f in fields(PlannerParams)}
        d['obstacle_timeout_s'] = 0.5
        get = declare_all(self, d)
        self.planner = LanePlanner(PlannerParams(**{f.name: type(f.default)(get(f.name)) for f in fields(PlannerParams)}))
        self.obs_timeout = float(get('obstacle_timeout_s'))
        self.obs, self.obs_t = [], 0.0
        self.us = [-1] * 6
        self.enabled = False
        self.pub = self.create_publisher(Float32MultiArray, 'lane/target', 10)
        self.pub_scale = self.create_publisher(Float32, 'plan/speed_scale', 10)
        self.create_subscription(Float32MultiArray, 'lane/center', self.on_lane, 10)
        self.create_subscription(ObstacleArray, 'perception/obstacles', self.on_obs, 10)
        self.create_subscription(Int32MultiArray, 'vehicle/ultrasonic', self.on_us, 10)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)

    def on_obs(self, msg):
        self.obs, self.obs_t = list(msg.obstacles), time.monotonic()

    def on_us(self, msg):
        if len(msg.data) == 6:
            self.us = list(msg.data)

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.planner.reset()
        self.enabled = msg.data

    def on_lane(self, msg):
        d = list(msg.data)
        if len(d) < 7:
            return
        now = time.monotonic()
        obs = self.obs if now - self.obs_t < self.obs_timeout else []
        left, right = (self.us[i] / 100.0 if self.us[i] > 0 else None for i in (2, 3))
        before = self.planner.target
        shift, scale = self.planner.update(tuple(d[4:7]) if d[0] > 0 else None, obs, left, right)
        if self.planner.target != before:
            self.get_logger().info(f'차로 변경 {before} -> {self.planner.target}  막힘 {self.planner.blocked}')
        if shift:
            d[4:7] = [float(v) for v in offset_poly(d[4:7], shift, d[2], d[3])]      # 곡선에 수직으로 밀기
        self.pub.publish(Float32MultiArray(data=d))
        self.pub_scale.publish(Float32(data=float(scale)))


def main():
    rclpy.init()
    node = LanePlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
