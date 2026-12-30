"""실차 출력 경계. ROS 없이 검증 가능한 함수.

라이다: 차량 정면 기준 좌우 sector_deg, +각도 왼쪽(CCW).
초음파 S1..6: 후방대각 좌/우, 문쪽 좌/우, 후면 좌/우.
-1은 무반사이며 연결 이상과 구분할 수 없으므로 후진 허가 근거로 사용하지 않는다.
"""
import math


def forward_clearance(ranges, angle_min, angle_increment, range_min, range_max,
                      offset_deg=0.0, sector_deg=40.0):
    """유효한 정면 스캔이 부족하면 None. 그 외 정면 최소 거리(m)."""
    if len(ranges) == 0 or not all(math.isfinite(v) for v in
            (angle_min, angle_increment, range_min, range_max, offset_deg, sector_deg)):
        return None
    if angle_increment == 0 or not 0 < sector_deg <= 90 or not 0 < range_min < range_max:
        return None
    sector = valid = 0
    nearest = range_max
    has_finite = False
    for i, value in enumerate(ranges):
        good = math.isfinite(value) and range_min <= value <= range_max
        has_finite |= good
        deg = (math.degrees(angle_min + i * angle_increment) + offset_deg + 180) % 360 - 180
        if abs(deg) > sector_deg:
            continue
        sector += 1
        if good:
            valid += 1
            nearest = min(nearest, value)
        elif value == math.inf:
            valid += 1
        elif math.isfinite(value) and 0 < value < range_min:
            # 최소 측정거리보다 가까운 물체는 안전하다고 간주하지 않는다.
            return 0.0
    if not has_finite or sector < 5 or valid < 0.6 * sector:
        return None
    return nearest


def motion_reason(command, state, state_age, front, scan_age, *, state_timeout=0.4,
                  scan_timeout=0.5, front_stop=0.65, rear_stop=30, side_stop=15):
    """빈 문자열이면 센서 조건 통과. 그 외에는 전체 출력 정지 이유."""
    if state is None or state_age > state_timeout:
        return 'ARDUINO_STATE_LOST'
    if not state.stop_supported:
        return 'FIRMWARE_UPDATE_REQUIRED'
    if state.steer_problem:
        return 'STEERING_FAULT_OR_UNCALIBRATED'
    _, left, right = command
    if left == 0 and right == 0:
        return ''
    if left != right:
        return 'MOTOR_COMMAND_MISMATCH'
    us = state.us_cm
    if len(us) != 6:
        return 'ULTRASONIC_INVALID'
    if any(0 <= us[i] <= side_stop for i in (2, 3)):
        return 'SIDE_OBSTACLE'
    if left > 0:
        if front is None or scan_age > scan_timeout:
            return 'LIDAR_LOST_OR_INVALID'
        if front <= front_stop:
            return 'FRONT_OBSTACLE'
    else:
        # S1, S2, S5, S6: 후방과 대각선 모두 실측이 있을 때만 후진.
        if any(us[i] < 0 for i in (0, 1, 4, 5)):
            return 'REAR_RANGE_UNKNOWN'
        if any(us[i] <= rear_stop for i in (0, 1, 4, 5)):
            return 'REAR_OBSTACLE'
    return ''
