"""원거리 신호등 인식 노드 (삼각대 설치 신호등 카메라 기반).

입력
- camera/traffic/image_raw (sensor_msgs/Image): 원거리 신호등 카메라 영상
출력
- perception/traffic_light (std_msgs/String): 'RED' | 'YELLOW' | 'GREEN' | 'NONE'
- traffic_light/debug      (sensor_msgs/Image): ROI 및 인식 결과 시각화

팁:
- params.yaml 의 roi_y_min/max, roi_x_min/max (0.0~1.0 비율)로 신호등이 보이는 영역만 지정하면
  바닥 반사나 주변 불빛 오인식을 크게 줄일 수 있습니다.
"""
from collections import deque
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

from .rosutil import SENSOR_QOS, declare_all


class TrafficLightNode(Node):
    def __init__(self):
        super().__init__('traffic_light_node')
        get = declare_all(self, {
            'image_topic': 'camera/traffic/image_raw',
            'roi_x_min': 0.15,
            'roi_x_max': 0.85,
            'roi_y_min': 0.0,
            'roi_y_max': 0.65,
            'min_pixels': 35,
            'min_saturation': 110,
            'min_value': 150,
            'vote_window': 5,
            'debug_every': 3,
        })
        self.roi = (
            float(get('roi_x_min')),
            float(get('roi_x_max')),
            float(get('roi_y_min')),
            float(get('roi_y_max')),
        )
        self.min_pixels = int(get('min_pixels'))
        self.min_s = int(get('min_saturation'))
        self.min_v = int(get('min_value'))
        self.history = deque(maxlen=max(1, int(get('vote_window'))))
        self.debug_every = max(1, int(get('debug_every')))
        self.count = 0
        self.br = CvBridge()

        self.pub = self.create_publisher(String, 'perception/traffic_light', 10)
        self.pub_dbg = self.create_publisher(Image, 'traffic_light/debug', SENSOR_QOS)
        self.create_subscription(Image, get('image_topic'), self.on_image, SENSOR_QOS)
        self.get_logger().info(f'신호등 인식 시작: topic={get("image_topic")}, roi={self.roi}')

    def classify_roi(self, bgr_roi):
        hsv = cv2.cvtColor(bgr_roi, cv2.COLOR_BGR2HSV)
        s_min, v_min = self.min_s, self.min_v

        red1 = cv2.inRange(hsv, (0, s_min, v_min), (10, 255, 255))
        red2 = cv2.inRange(hsv, (165, s_min, v_min), (179, 255, 255))
        mask_red = cv2.bitwise_or(red1, red2)
        mask_yellow = cv2.inRange(hsv, (15, s_min, v_min), (35, 255, 255))
        mask_green = cv2.inRange(hsv, (40, s_min, v_min), (95, 255, 255))

        kernel = np.ones((3, 3), np.uint8)
        counts = {
            'RED': int(np.count_nonzero(cv2.morphologyEx(mask_red, cv2.MORPH_OPEN, kernel))),
            'YELLOW': int(np.count_nonzero(cv2.morphologyEx(mask_yellow, cv2.MORPH_OPEN, kernel))),
            'GREEN': int(np.count_nonzero(cv2.morphologyEx(mask_green, cv2.MORPH_OPEN, kernel))),
        }
        best_label, best_cnt = max(counts.items(), key=lambda kv: kv[1])
        if best_cnt < self.min_pixels:
            return 'NONE', counts
        return best_label, counts

    def on_image(self, msg):
        bgr = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = bgr.shape[:2]
        x0 = max(0, min(w - 1, int(w * self.roi[0])))
        x1 = max(x0 + 1, min(w, int(w * self.roi[1])))
        y0 = max(0, min(h - 1, int(h * self.roi[2])))
        y1 = max(y0 + 1, min(h, int(h * self.roi[3])))

        raw_state, counts = self.classify_roi(bgr[y0:y1, x0:x1])
        self.history.append(raw_state)
        if 'RED' in self.history:
            voted = 'RED'
        elif 'YELLOW' in self.history:
            voted = 'YELLOW'
        elif len(self.history) == self.history.maxlen and all(x == 'GREEN' for x in self.history):
            voted = 'GREEN'
        else:
            voted = 'NONE'

        self.pub.publish(String(data=voted))
        self.count += 1
        if self.count % self.debug_every == 0 and self.pub_dbg.get_subscription_count() > 0:
            dbg = bgr.copy()
            color_map = {
                'RED': (0, 0, 255),
                'YELLOW': (0, 255, 255),
                'GREEN': (0, 255, 0),
                'NONE': (180, 180, 180),
            }
            col = color_map[voted]
            cv2.rectangle(dbg, (x0, y0), (x1, y1), col, 2)
            text = f'{voted} (R:{counts["RED"]} Y:{counts["YELLOW"]} G:{counts["GREEN"]})'
            cv2.putText(dbg, text, (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, col, 2)
            self.pub_dbg.publish(self.br.cv2_to_imgmsg(dbg, encoding='bgr8'))


def main():
    rclpy.init()
    node = TrafficLightNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
