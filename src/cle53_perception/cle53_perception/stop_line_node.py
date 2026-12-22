"""camera/image_raw -> perception/stop_line (Float32: 앞범퍼에서 정지선까지 m, 없으면 -1).

위에서 본 시점 보정값(bev.*)은 v0.1 의 params.yaml 을 그대로 쓴다.
"""
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from cv_bridge import CvBridge
from cle53_driving.core.config import BEV_DEFAULTS, build_birdeye
from cle53_driving.rosutil import SENSOR_QOS, declare_all

from .core.stop_line import find_stop_line


class StopLineNode(Node):
    def __init__(self):
        super().__init__('stop_line_node')
        get = declare_all(self, dict(BEV_DEFAULTS, min_contrast=35))
        self.be = build_birdeye(get)
        self.min_contrast = int(get('min_contrast'))
        self.br = CvBridge()
        self.pub = self.create_publisher(Float32, 'perception/stop_line', 10)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, SENSOR_QOS)

    def on_image(self, msg):
        gray = cv2.cvtColor(self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8'), cv2.COLOR_BGR2GRAY)
        d = find_stop_line(self.be.warp(gray), self.be.valid_mask(gray.shape), self.be.x_min, self.be.y_max,
                           self.be.res, min_contrast=self.min_contrast)
        self.pub.publish(Float32(data=-1.0 if d is None else d))


def main():
    rclpy.init()
    node = StopLineNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
