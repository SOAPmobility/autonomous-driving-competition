"""Gazebo 의 실제 차 위치로 채점하고, 끝나면 결과(json)와 주행 궤적 그림을 저장한다."""
import json
import math
import os

import cv2
import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node
from cle53_driving.rosutil import declare_all

from .core.referee import Referee
from .core.world import Track


def heading(q):
    """차 앞쪽 방향. 교육용 모델은 -y 가 앞."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)) - math.pi / 2


class RefereeNode(Node):
    def __init__(self):
        super().__init__('referee_node')
        get = declare_all(self, {'texture': '', 'laps': 2, 'allow_center': False, 'time_limit': 240.0,
                                 'out_dir': '~/cle53_sim_result', 'vehicle': 'ego_vehicle', 'obstacle_prefix': 'obstacle'})
        self.img = cv2.imread(get('texture'))
        if self.img is None:
            raise RuntimeError(f"트랙 그림을 열 수 없습니다: {get('texture')}")
        self.ref = Referee(Track(self.img), int(get('laps')), bool(get('allow_center')), float(get('time_limit')))
        self.out = os.path.expanduser(get('out_dir'))
        self.name, self.prefix = get('vehicle'), get('obstacle_prefix')
        self.last_t, self.saved, self.obstacles = None, False, []
        self.create_subscription(ModelStates, '/sim/model_states', self.on_states, 10)
        self.create_timer(10.0, lambda: self.saved or self.get_logger().info(str(self.ref.summary())))

    def on_states(self, msg):
        if self.name not in msg.name or self.saved:
            return
        t = self.get_clock().now().nanoseconds * 1e-9        # use_sim_time: 시뮬레이션 시각
        dt = 0.0 if self.last_t is None else t - self.last_t
        self.last_t = t
        i = msg.name.index(self.name)
        p, q, v = msg.pose[i].position, msg.pose[i].orientation, msg.twist[i].linear
        yaw = heading(q)
        self.obstacles = [(o.position.x, o.position.y, heading(o.orientation) + math.pi / 2)      # 장애물 모델은 +x 가 앞
                          for n, o in zip(msg.name, msg.pose) if n.startswith(self.prefix)]
        if self.ref.update(t, p.x, p.y, yaw, math.hypot(v.x, v.y), dt, self.obstacles):
            self.save()

    def save(self):
        self.saved = True
        os.makedirs(self.out, exist_ok=True)
        res = self.ref.summary()
        with open(os.path.join(self.out, 'result.json'), 'w', encoding='utf-8') as fp:
            json.dump(res, fp, ensure_ascii=False, indent=2)
        k = 2
        img = cv2.resize(self.img, None, fx=k, fy=k)

        def px(x, y):
            u, v = self.ref.track.pixel(x, y)
            return int(u * k), int(v * k)
        for a, b in zip(self.ref.path, self.ref.path[1:]):
            cv2.line(img, px(*a[1:3]), px(*b[1:3]), (0, 200, 255), 4, cv2.LINE_AA)
        for _, x, y in self.ref.pen:
            cv2.circle(img, px(x, y), 14, (0, 0, 255), 4, cv2.LINE_AA)
        for x, y, _ in self.obstacles:
            cv2.circle(img, px(x, y), 22, (255, 80, 0), -1, cv2.LINE_AA)
        if self.ref.path:
            cv2.circle(img, px(*self.ref.path[-1][1:3]), 12, (255, 0, 255), -1, cv2.LINE_AA)
        cv2.imwrite(os.path.join(self.out, 'path.png'), img)
        self.get_logger().info(f'채점 끝: {json.dumps(res, ensure_ascii=False)}  저장: {self.out}')


def main():
    rclpy.init()
    node = RefereeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if not node.saved:
            node.save()
        node.destroy_node()
        rclpy.try_shutdown()
