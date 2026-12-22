"""signal/image_raw (신호등 카메라) -> perception/traffic_light (TrafficLight)."""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from cle53_driving.rosutil import SENSOR_QOS, declare_all
from cle53_interfaces.msg import TrafficLight

from .core.traffic_light import StableState, classify


class TrafficLightNode(Node):
    def __init__(self):
        super().__init__('traffic_light_node')
        # roi: 영상에서 신호등이 보이는 영역 비율 [왼쪽, 위, 오른쪽, 아래]
        get = declare_all(self, {'roi': [0.0, 0.0, 1.0, 0.7], 'min_area': 60, 'min_circularity': 0.6, 'need_frames': 4})
        self.roi, self.area, self.circ = list(get('roi')), float(get('min_area')), float(get('min_circularity'))
        self.stable = StableState(int(get('need_frames')))
        self.br = CvBridge()
        self.pub = self.create_publisher(TrafficLight, 'perception/traffic_light', 10)
        self.create_subscription(Image, 'signal/image_raw', self.on_image, SENSOR_QOS)

    def on_image(self, msg):
        img = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = img.shape[:2]
        x0, y0, x1, y1 = self.roi
        crop = img[int(y0 * h):int(y1 * h), int(x0 * w):int(x1 * w)]
        state = self.stable.update(classify(crop, self.area, self.circ))
        self.pub.publish(TrafficLight(header=msg.header, state=state))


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
