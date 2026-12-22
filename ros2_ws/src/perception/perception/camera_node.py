"""USB 웹캠 -> sensor_msgs/Image (bgr8).

차선 BEV 카메라, 원거리 신호등 카메라 등 여러 대를 동시에 띄울 수 있도록
노드 이름(name)과 topic/device 파라미터를 launch 또는 params.yaml 에서 지정합니다.
같은 모델 카메라 구분 시 device 에 /dev/v4l/by-path/... 경로를 사용하세요.
"""
import time
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

from .rosutil import SENSOR_QOS, declare_all


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')
        get = declare_all(self, {
            'device': '/dev/video0',
            'width': 640,
            'height': 480,
            'fps': 30,
            'topic': 'camera/lane/image_raw',
            'frame_id': 'camera_lane',
            'mjpg': True,
        })
        self.device = get('device')
        self.w = int(get('width'))
        self.h = int(get('height'))
        self.fps = int(get('fps'))
        self.mjpg = bool(get('mjpg'))
        self.frame_id = get('frame_id')
        self.pub = self.create_publisher(Image, get('topic'), SENSOR_QOS)
        self.br = CvBridge()
        self.cap = None
        self.fail = 0
        self.open()
        self.timer = self.create_timer(1.0 / max(1, self.fps * 2), self.tick)

    def open(self):
        dev = int(self.device) if str(self.device).isdigit() else self.device
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if self.mjpg:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        if self.cap.isOpened():
            self.get_logger().info(
                f'카메라 열림: {self.device} -> {self.pub.topic_name} '
                f'({int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
                f'{int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))})'
            )
        else:
            self.get_logger().error(f'카메라를 열 수 없음: {self.device}')

    def tick(self):
        if self.cap is None or not self.cap.isOpened():
            time.sleep(0.5)
            self.open()
            return
        ok, frame = self.cap.read()
        if not ok:
            self.fail += 1
            if self.fail > 30:
                self.get_logger().warn(f'프레임 끊김({self.device}) → 재연결')
                self.cap.release()
                self.cap = None
                self.fail = 0
            return
        self.fail = 0
        msg = self.br.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = CameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        rclpy.try_shutdown()
