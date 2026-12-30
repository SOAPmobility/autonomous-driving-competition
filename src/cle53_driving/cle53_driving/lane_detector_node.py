"""차로 인식 노드 (높은 시야각 BEV 카메라 기반).

mode = 'lines'  : camera/lane/image_raw 에서 OpenCV로 흰 선과 횡단보도 인식
mode = 'region' : 주최측 yolov8_node 의 detections(interfaces_pkg/DetectionArray)에서
                  region_class(기본 lane2) 영역으로 차로 중심 추정

출력
- lane/center (std_msgs/Float32MultiArray):
    [confidence, crosswalk(0/1), y_lo, y_hi, a, b, c, left_type, right_type]
    중심선 x = a*y^2 + b*y + c (m),  선 종류 0 = 모름, 1 = 실선, 2 = 점선
    (region 모드는 선 종류를 알 수 없어 항상 0)
- lane/debug  (sensor_msgs/Image): BEV 디버그 영상
"""
import time
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray
from cv_bridge import CvBridge

from .rosutil import SENSOR_QOS, declare_all
from .core.config import BEV_DEFAULTS, lane_defaults, build_birdeye, build_dataclass
from .core.lane import LaneDetector, LaneParams, polygons_to_mask


class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector_node')
        defaults = {
            'mode': 'lines',
            'image_topic': 'camera/image_raw',
            'detections_topic': 'detections',
            'region_class': 'lane2',
            'debug_every': 3,
        }
        defaults.update(BEV_DEFAULTS)
        defaults.update(lane_defaults())
        get = declare_all(self, defaults)
        self.mode = get('mode')
        self.region_class = get('region_class')
        self.debug_every = max(1, int(get('debug_every')))
        self.det = LaneDetector(build_birdeye(get), build_dataclass(LaneParams, 'lane', get))
        self.br = CvBridge()
        self.last_bgr = None
        self.last_bgr_t = 0.0
        self.count = 0

        self.pub = self.create_publisher(Float32MultiArray, 'lane/center', 10)
        self.pub_dbg = self.create_publisher(Image, 'lane/debug', SENSOR_QOS)
        self.create_subscription(Image, get('image_topic'), self.on_image, SENSOR_QOS)
        if self.mode == 'region':
            from interfaces_pkg.msg import DetectionArray
            self.create_subscription(DetectionArray, get('detections_topic'), self.on_detections, 10)
        self.get_logger().info(f'차로 인식 시작: mode={self.mode}, topic={get("image_topic")}')

    def on_image(self, msg):
        bgr = self.br.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.mode == 'lines':
            est = self.det.detect_from_lines(bgr)
            self.publish(est, self.det.crosswalk)
        else:
            self.last_bgr = bgr
            self.last_bgr_t = time.monotonic()

    def on_detections(self, msg):
        if time.monotonic() - self.last_bgr_t > 0.3:
            return
        polys, h, w = [], 480, 640
        for d in msg.detections:
            if d.class_name == self.region_class and len(d.mask.data) >= 3:
                polys.append([(p.x, p.y) for p in d.mask.data])
                h, w = d.mask.height, d.mask.width
        if self.last_bgr is not None:
            h, w = self.last_bgr.shape[:2]
        mask = polygons_to_mask(polys, h, w)
        est = self.det.detect_from_region(mask, self.last_bgr)
        self.publish(est, False)

    def publish(self, est, crosswalk):
        a, b, c = [float(v) for v in est.center_poly]
        out = Float32MultiArray()
        out.data = [
            float(est.confidence if est.ok else 0.0),
            1.0 if crosswalk else 0.0,
            float(est.y_lo),
            float(est.y_hi),
            a, b, c,
            float(est.left_type), float(est.right_type),
        ]
        self.pub.publish(out)
        self.count += 1
        if (
            self.det.debug is not None
            and self.count % self.debug_every == 0
            and self.pub_dbg.get_subscription_count() > 0
        ):
            self.pub_dbg.publish(self.br.cv2_to_imgmsg(np.ascontiguousarray(self.det.debug), encoding='bgr8'))


def main():
    rclpy.init()
    node = LaneDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
