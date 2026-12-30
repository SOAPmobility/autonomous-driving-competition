"""평행주차 기하 계산 (ROS 없이 동작).

주차 좌표 약속 (주행 쪽 좌표와 다름. 주차 모듈 안에서만 사용)
- X = 주차열과 나란한 전진 방향(+), Y = 왼쪽(+, 주차 칸 쪽), yaw = 반시계(+), 단위 m, rad
- 차의 기준점은 뒷바퀴 축 가운데
- 규정집 그림에서 IN -> OUT 으로 가면 평행주차 칸은 차의 '왼쪽'에 있음
"""
from dataclasses import dataclass
import math


@dataclass
class CarGeometry:
    """★ 표시는 실측 필요. 기본값은 v0.1 params.yaml 과 규정 최대 크기에서 가져온 임시값."""
    wheelbase: float = 0.80        # ★
    front_overhang: float = 0.20   # ★ 앞바퀴 축 ~ 센서 포함 앞 끝
    rear_overhang: float = 0.10    # ★ 뒷바퀴 축 ~ 센서 포함 뒤 끝
    width: float = 0.55            # ★ 센서 포함 폭
    min_turn_radius: float = 1.40  # ★ 뒷바퀴 축 가운데가 그리는 원의 반경
    side_sensor_x: float = 0.40    # ★ 뒷바퀴 축 ~ 좌측면 초음파(S3) 앞뒤 거리

    @property
    def length(self):
        return self.front_overhang + self.wheelbase + self.rear_overhang


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def s_curve(lateral, radius):
    """왼쪽으로 lateral 만큼 옮기는 후진 S자(같은 반경의 원호 2개).

    반환: (원호 각도 rad, 뒤로 가는 거리 m)
    """
    if lateral <= 0:
        raise ValueError('lateral 은 0보다 커야 합니다')
    c = 1.0 - lateral / (2.0 * radius)
    if c < 0:
        raise ValueError('옆으로 너무 멀어서 원호 2개로는 들어갈 수 없습니다')
    theta = math.acos(c)
    return theta, 2.0 * radius * math.sin(theta)


def min_gap_length(car, neighbor_inset=0.0):
    """한 번에 들어가는 데 필요한 두 기준 차량 사이의 최소 길이(m).

    주차 자리에서 핸들을 끝까지 꺾고 나올 때 앞쪽 바깥 모서리가 앞차를 스치지 않는 길이와 같음.
    neighbor_inset: 기준 차량의 옆면이 우리 차 옆면보다 안쪽(왼쪽)으로 들어가 있는 거리
    """
    r = car.min_turn_radius
    outer2 = (r + car.width / 2) ** 2 + (car.wheelbase + car.front_overhang) ** 2
    side = r - car.width / 2 + neighbor_inset
    return car.rear_overhang + math.sqrt(outer2 - side ** 2)
