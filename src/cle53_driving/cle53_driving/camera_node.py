"""USB 웹캠 -> camera/image_raw (sensor_msgs/Image, bgr8).

같은 모델의 카메라 2대를 구분하려면 device 에 /dev/v4l/by-path/... 경로를 쓰세요(꽂는 포트 기준으로 고정).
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
        get = declare_all(self, {'device': '/dev/video0', 'width': 640, 'height': 480, 'fps': 30,
                                 'topic': 'camera/image_raw', 'frame_id': 'camera', 'mjpg': True})
        self.device, self.w, self.h, self.fps = get('device'), get('width'), get('height'), get('fps')
        self.mjpg = get('mjpg')
        self.frame_id = get('frame_id')
        self.pub = self.create_publisher(Image, get('topic'), SENSOR_QOS)
        self.br = CvBridge()
        self.cap = None
        self.open()
        self.timer = self.create_timer(1.0 / (self.fps * 2), self.tick)   # 카메라보다 빨리 돌며 새 프레임만 보냄
        self.fail = 0

    def open(self):
        if self.cap is not None:
            self.cap.release()
        dev = int(self.device) if str(self.device).isdigit() else self.device
        self.cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
        if self.mjpg:   # 카메라 2대를 함께 쓰려면 MJPG 필수(YUYV는 USB 대역폭을 다 씀)
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.h)
        self.cap.set(cv2.CAP_PROP_FPS, self.fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)     # 오래된 프레임이 쌓이지 않게(지연 감소)
        if self.cap.isOpened():
            self.get_logger().info(f'카메라 열림: {self.device} '
                                   f'{int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x{int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}')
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
            if self.fail > 30:      # USB 재연결 등으로 끊긴 경우 다시 열기
                self.get_logger().warn('프레임이 안 들어와서 카메라를 다시 엽니다')
                self.cap.release()
                self.cap = None
                self.fail = 0
            return
        self.fail = 0
        if frame.shape[:2] != (self.h, self.w):
            self.get_logger().error('영상 해상도가 보정 설정과 다름: 출력 차단', throttle_duration_sec=2.0)
            return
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
