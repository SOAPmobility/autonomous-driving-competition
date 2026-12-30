"""학습용 영상 저장: record/enable 이 True 인 동안 camera/image_raw 를 일정 간격으로 jpg 저장.

저장 위치: out_dir/YYYYmmdd_HHMMSS/000001.jpg ...
"""
import os
import time
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from cv_bridge import CvBridge

from .rosutil import SENSOR_QOS, declare_all


class RecorderNode(Node):
    def __init__(self):
        super().__init__('recorder_node')
        get = declare_all(self, {'image_topic': 'camera/image_raw', 'out_dir': os.path.expanduser('~/cle53_data'),
                                 'save_hz': 5.0, 'start_enabled': False, 'jpeg_quality': 92})
        self.out_root = os.path.expanduser(get('out_dir'))
        self.period = 1.0 / float(get('save_hz'))
        self.quality = int(get('jpeg_quality'))
        self.enabled = False
        self.dir = None
        self.last = 0.0
        self.n = 0
        self.br = CvBridge()
        self.create_subscription(Image, get('image_topic'), self.on_image, SENSOR_QOS)
        self.create_subscription(Bool, 'record/enable', lambda m: self.set_enabled(m.data), 10)
        if get('start_enabled'):
            self.set_enabled(True)

    def set_enabled(self, on):
        if on and not self.enabled:
            self.dir = os.path.join(self.out_root, time.strftime('%Y%m%d_%H%M%S'))
            os.makedirs(self.dir, exist_ok=True)
            self.n = 0
            self.get_logger().info(f'녹화 시작 → {self.dir}')
        elif not on and self.enabled:
            self.get_logger().info(f'녹화 끝: {self.n}장')
        self.enabled = on

    def on_image(self, msg):
        now = time.monotonic()
        if not self.enabled or now - self.last < self.period:
            return
        self.last = now
        self.n += 1
        img = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        cv2.imwrite(os.path.join(self.dir, f'{self.n:06d}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])


def main():
    rclpy.init()
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
