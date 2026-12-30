"""통합 주행 판단 노드: 차선 추종 + 라이다 장애물 대응 + 신호등 정차 -> cmd/auto.

입력
- lane/center              (Float32MultiArray): BEV 차선 추정 결과
- perception/obstacles     (Float32MultiArray): [front, left, right, emergency, path, left_blocked, right_blocked]
- perception/traffic_light (String)           : 'RED' | 'YELLOW' | 'GREEN' | 'NONE'
- auto/enable              (Bool)             : 자율주행 활성화 스위치 (teleop_key_node 'm')
출력
- cmd/auto                 (Int32MultiArray)  : [steer -100~100, left_pwm, right_pwm]
- planning/target_lane     (Float32MultiArray): 가려는 차로 중심선 [a, b, c] (라이다 노드가 사용)
- planning/state           (String)           : '상태|왼쪽 선|오른쪽 선' (화면 표시용)

우선순위:
1) auto/enable == False           -> 정지 [0, 0, 0]
2) 라이다 긴급정지·수신 끊김 (use_lidar) -> 정지 [0, 0, 0]
3) 신호등 적색/황색 (use_traffic_light) -> 정지 [0, 0, 0] (초록불 시 즉시 출발)
4) 내 차로 앞 장애물 (use_lidar)   -> 오른쪽 우선, 점선이고 비어 있는 옆 차로로 변경. 없으면 정지
5) 기본 BEV 퓨어 퍼슈트 차선 추종
"""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, Int32MultiArray, Bool, String

from .rosutil import CMD_QOS, declare_all
from .core.avoid import AVOID, BLOCKED, Avoider, Obstacles
from .core.config import avoid_defaults, build_avoid_params, build_control_params, control_defaults
from .core.control import PurePursuit, LaneTarget


class LaneFollowerNode(Node):
    def __init__(self):
        super().__init__('lane_follower_node')
        defaults = {
            'rate_hz': 20.0,
            'lane_timeout_s': 0.3,
            'sensor_timeout_s': 0.5,
            'log_every': 10,
            'use_lidar': True,
            'allow_avoidance': False,
            'use_traffic_light': False,
            'stop_only_on_crosswalk': True,
            'crosswalk_hold_s': 2.0,
        }
        defaults.update(control_defaults())
        defaults.update(avoid_defaults())
        get = declare_all(self, defaults)

        self.ctrl = PurePursuit(build_control_params(get))
        self.avoider = Avoider(build_avoid_params(get))
        self.lane_timeout = float(get('lane_timeout_s'))
        self.sensor_timeout = float(get('sensor_timeout_s'))
        self.log_every = int(get('log_every'))
        self.use_lidar = bool(get('use_lidar'))
        self.allow_avoidance = bool(get('allow_avoidance'))
        self.traffic_hold = False
        self.use_traffic = bool(get('use_traffic_light'))
        self.stop_only_on_crosswalk = bool(get('stop_only_on_crosswalk'))
        self.crosswalk_hold_s = float(get('crosswalk_hold_s'))

        self.lane = None
        self.line_types = (0, 0)
        self.lane_t = 0.0
        self.crosswalk_t = 0.0
        self.obs = None
        self.obs_t = 0.0
        self.light = 'NONE'
        self.light_t = 0.0
        self.enabled = False
        self.n = 0

        self.pub = self.create_publisher(Int32MultiArray, 'cmd/auto', CMD_QOS)
        self.pub_target = self.create_publisher(Float32MultiArray, 'planning/target_lane', 10)
        self.pub_state = self.create_publisher(String, 'planning/state', 10)
        self.create_subscription(Float32MultiArray, 'lane/center', self.on_lane, 10)
        self.create_subscription(Float32MultiArray, 'perception/obstacles', self.on_obstacles, 10)
        self.create_subscription(String, 'perception/traffic_light', self.on_light, 10)
        self.create_subscription(Bool, 'auto/enable', self.on_enable, 10)

        self.dt = 1.0 / float(get('rate_hz'))
        self.create_timer(self.dt, self.tick)
        p = self.ctrl.p
        self.get_logger().info(
            f'판단 노드 시작: wheelbase={p.wheelbase}m, base_pwm={p.base_pwm}, '
            f'use_lidar={self.use_lidar}, use_traffic_light={self.use_traffic}'
        )

    def on_lane(self, msg):
        d = list(msg.data)
        if len(d) < 7 or not all(np.isfinite(d[:7])) or d[2] > d[3]:
            return
        now = time.monotonic()
        is_cw = d[1] > 0.5
        if is_cw:
            self.crosswalk_t = now
        self.lane = LaneTarget(
            ok=d[0] > 0,
            confidence=d[0],
            center_poly=np.array(d[4:7]),
            y_lo=d[2],
            y_hi=d[3],
            crosswalk=is_cw,
        )
        self.line_types = (int(d[7]), int(d[8])) if len(d) >= 9 else (0, 0)
        self.lane_t = now

    def on_obstacles(self, msg):
        d = list(msg.data)
        if len(d) >= 7 and all(np.isfinite(d[:7])):
            self.obs = d[:7]
            self.obs_t = time.monotonic()

    def on_light(self, msg):
        self.light = str(msg.data).upper()
        self.light_t = time.monotonic()

    def on_enable(self, msg):
        if msg.data and not self.enabled:
            self.ctrl.reset()
            self.avoider.reset()
            self.traffic_hold = False
            self.get_logger().info('자율주행 시작')
        elif not msg.data and self.enabled:
            self.get_logger().info('자율주행 정지')
        self.enabled = msg.data

    def tick(self):
        out = Int32MultiArray()
        now = time.monotonic()
        lane = self.lane if (now - self.lane_t) < self.lane_timeout else None
        obs_fresh = self.obs is not None and (now - self.obs_t) < self.sensor_timeout
        obs = Obstacles(self.obs[4], self.obs[5] > 0.5, self.obs[6] > 0.5) if obs_fresh else None

        if not self.enabled:
            out.data = [0, 0, 0]
            self.pub.publish(out)
            self._publish_preview(lane, obs)
            return

        # 1) 라이다 긴급정지 / 수신 끊김
        if self.use_lidar and not obs_fresh:
            self._stop(out, 'LIDAR_LOST', '라이다 처리 결과가 안 들어옴')
            return
        if self.use_lidar and self.obs[3] > 0.5:
            self._stop(out, 'LIDAR_STOP', f'front={self.obs[0]:.2f}m')
            return

        # 2) 신호등 적색/황색 정차 체크
        light_fresh = (now - self.light_t) < self.sensor_timeout
        near_crosswalk = (now - self.crosswalk_t) < self.crosswalk_hold_s
        if self.use_traffic and ((not self.stop_only_on_crosswalk) or near_crosswalk):
            if not light_fresh or self.light != 'GREEN':
                self.traffic_hold = True
        if self.use_traffic and self.traffic_hold:
            if light_fresh and self.light == 'GREEN':
                self.traffic_hold = False
            else:
                self._stop(out, 'TRAFFIC_STOP', '신호 확인 또는 초록불 대기')
                return

        # 영상 수신 끊김 / 차선 판단 실패 시 출발하지 않음.
        if lane is None or not lane.ok or lane.confidence < self.ctrl.p.min_confidence:
            self.ctrl.reset()
            self._stop(out, 'LANE_LOST', '유효한 차선 재확인')
            return

        # 3) 장애물이 있으면 목표 차로를 옆 차로로 바꾼다
        target = self.avoider.update(lane, obs if self.use_lidar and self.allow_avoidance else None, *self.line_types)
        if target is not None and target.ok:
            self.pub_target.publish(Float32MultiArray(data=[float(v) for v in target.center_poly]))
        if self.avoider.state == BLOCKED:
            self._stop(out, 'BLOCKED', f'path={obs.path:.2f}m, 넘어갈 수 있는 점선 차로 없음')
            return

        # 4) 목표 차로 퓨어 퍼슈트 추종 (차로 변경 중에는 짧게 보고 저속)
        avoiding = self.avoider.state == AVOID
        s, l, r = self.ctrl.update(target, self.dt, self.avoider.p.lookahead if avoiding else None)
        state_tag = 'LANE'
        if avoiding:
            l = r = min(l, self.ctrl.p.min_pwm)
            state_tag = 'AVOID_RIGHT' if self.avoider.dir > 0 else 'AVOID_LEFT'

        out.data = [s, l, r]
        self.pub.publish(out)
        dbg = self.ctrl.last_debug
        detail = f'lost={dbg["lost"]:.1f}s' if 'lost' in dbg else f'x={dbg["x"]:+.2f}m k={dbg["k"]:+.2f}'
        self._publish_state(state_tag, self.avoider.types)
        self._log_status(state_tag, s, l, detail)

    def _stop(self, out, tag, detail):
        out.data = [0, 0, 0]
        self.pub.publish(out)
        self._publish_state(tag, self.line_types)
        self._log_status(tag, 0, 0, detail)

    def _publish_state(self, tag, types):
        self.pub_state.publish(String(data=f'{tag}|{types[0]}|{types[1]}'))

    def _publish_preview(self, lane, obs):
        """자율주행이 꺼져 있을 때: 지금 켜면 어떻게 판단할지만 보여 준다(모터 명령 없음)."""
        types = self.line_types if lane is not None and lane.ok else (0, 0)
        if lane is not None and lane.ok:
            self.pub_target.publish(Float32MultiArray(data=[float(v) for v in lane.center_poly]))
        tag = 'OFF'
        if obs is not None and obs.path <= self.avoider.p.avoid_dist:
            tag = {1: 'OFF_RIGHT', -1: 'OFF_LEFT', 0: 'OFF_BLOCKED'}[self.avoider.choose(obs, types)]
        self._publish_state(tag, types)

    def _log_status(self, tag, steer, pwm, detail):
        self.n += 1
        if self.log_every > 0 and self.n % self.log_every == 0:
            self.get_logger().info(f'[{tag}] steer={steer:+4d} pwm={pwm:3d} ({detail})')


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
