#!/usr/bin/env python3
"""calibration/vehicle.yaml 을 검사하고 ROS 설정과 아두이노 헤더를 만든다.

  python3 calibration/apply.py           # 만들기 + 안 잰 항목 보기
  python3 calibration/apply.py --check   # 만들어 둔 파일이 최신인지만 검사
"""
import argparse
import os
import sys

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SOURCE = os.path.join(ROOT, 'calibration', 'vehicle.yaml')
ROS_OUT = os.path.join(ROOT, 'src', 'cle53_bringup', 'config', 'calibration.yaml')
INO_OUT = os.path.join(ROOT, 'cle53_code_v0.1', 'cle53_code', 'arduino', 'cle53_drive', 'calibration.h')
CREEP_PWM = 65          # mission.yaml 의 creep_pwm 과 같아야 함


class CalibrationError(ValueError):
    pass


def load(path=SOURCE):
    with open(path, encoding='utf-8') as fp:
        data = yaml.safe_load(fp)
    values, missing = {}, []
    for group, items in data.items():
        for name, item in items.items():
            values[f'{group}.{name}'] = item['value']
            if item['measured'] is not True:
                missing.append(f'{group}.{name}')
    return values, missing


def need(cond, msg):
    if not cond:
        raise CalibrationError(msg)


def steering_table(v):
    """각도-저항 표 -> (명령 -100~100, pot) 표. 왼쪽 끝 = -100, 가운데 = 0, 오른쪽 끝 = +100."""
    t = sorted((float(a), int(p)) for a, p in v['steering.angle_to_pot'])
    angles, pots = [a for a, _ in t], [p for _, p in t]
    need(len(t) >= 3 and angles[0] < 0 < angles[-1] and 0.0 in angles,
         'steering.angle_to_pot: 왼쪽 끝(-), 0도, 오른쪽 끝(+) 값이 모두 있어야 합니다')
    need(all(5 <= p <= 1018 for p in pots), 'steering.angle_to_pot: pot 은 5~1018 이어야 합니다(배선 확인)')
    diff = [b - a for a, b in zip(pots, pots[1:])]
    need(all(d > 0 for d in diff) or all(d < 0 for d in diff),
         'steering.angle_to_pot: 각도가 커질 때 pot 이 한 방향으로만 변해야 합니다')
    margin = v['steering.end_margin_pot']
    zero = pots[angles.index(0.0)]
    need(0 <= margin < min(abs(zero - pots[0]), abs(pots[-1] - zero)), 'steering.end_margin_pot 이 너무 큽니다')
    return [(round(100 * a / (angles[-1] if a > 0 else -angles[0])), p) for a, p in t]


def speed_line(table):
    """[PWM, m/s] 표를 직선으로 맞춰 (속도/PWM, 바퀴가 돌기 시작하는 PWM)을 구한다."""
    need(len(table) >= 2, 'drive.pwm_to_speed: 2개 이상 필요합니다')
    n = len(table)
    mx, my = sum(p for p, _ in table) / n, sum(s for _, s in table) / n
    sxx = sum((p - mx) ** 2 for p, _ in table)
    need(sxx > 0, 'drive.pwm_to_speed: 서로 다른 PWM 이 필요합니다')
    k = sum((p - mx) * (s - my) for p, s in table) / sxx
    need(k > 0, 'drive.pwm_to_speed: PWM 이 커지면 속도도 커져야 합니다')
    return k, max(0, round(mx - my / k))


def ros_params(v, missing):
    for key in ('body.wheelbase', 'body.width', 'steering.min_turn_radius', 'drive.steer_settle_s'):
        need(v[key] > 0, f'{key}: 0보다 커야 합니다')
    front = v['body.wheelbase'] + v['body.front_overhang']
    length = front + v['body.rear_overhang']
    need(length <= 1.10 + 1e-6, f'차 길이 {length:.2f}m 가 규정 1.10m 를 넘습니다 (규정집 3.2)')
    need(v['body.width'] <= 0.60, f"차 폭 {v['body.width']}m 가 규정 0.60m 를 넘습니다 (규정집 3.2)")
    k, deadband = speed_line(v['drive.pwm_to_speed'])
    lidar, s3 = v['sensors.lidar'], v['sensors.ultrasonic_s3_left']
    r3 = lambda x: round(float(x), 4) + 0.0   # noqa: E731
    return {
        '/**': {'ros__parameters': {
            'bev': {'image_pts': [float(x) for x in v['cameras.lane_bev_image_pts']],
                    'ground_pts': [float(x) for x in v['cameras.lane_bev_ground_pts']]},
            'control': {'wheelbase': r3(v['body.wheelbase']), 'bumper_to_rear_axle': r3(front),
                        'min_turn_radius': r3(v['steering.min_turn_radius'])}}},
        'obstacle_detector_node': {'ros__parameters': {
            'mount_x': r3(-lidar['y']), 'mount_y': r3(lidar['x'] - front), 'mount_yaw_deg': r3(lidar['yaw_deg'])}},
        'mission_manager_node': {'ros__parameters': {
            'creep_mps': r3(max(0.01, k * (CREEP_PWM - deadband))),
            'unmeasured': ', '.join(missing)}},
        'parking_node': {'ros__parameters': {
            'car': {'wheelbase': r3(v['body.wheelbase']), 'front_overhang': r3(v['body.front_overhang']),
                    'rear_overhang': r3(v['body.rear_overhang']), 'width': r3(v['body.width']),
                    'min_turn_radius': r3(v['steering.min_turn_radius']), 'side_sensor_x': r3(s3['x'])},
            'parking': {'speed_per_pwm': round(k, 6), 'pwm_deadband': deadband,
                        'steer_settle_s': r3(v['drive.steer_settle_s'])}}},
    }


def header(v, missing):
    table = steering_table(v)
    ready = 'steering.angle_to_pot' not in missing
    cmds, pots = ', '.join(str(c) for c, _ in table), ', '.join(str(p) for _, p in table)
    return f'''// 자동 생성 파일. 직접 고치지 말고 calibration/vehicle.yaml 을 고친 뒤 calibration/apply.py 를 실행하세요.
#pragma once
// 조향 실측 전이면 false: 조향모터가 위치 제어로 움직이지 않음 (M 명령으로만 짧게 구동)
const bool STEER_CALIBRATED = {str(ready).lower()};
const int STEER_POINTS = {len(table)};
const int STEER_CMD[STEER_POINTS] = {{{cmds}}};   // -100 = 왼쪽 끝, 0 = 가운데, +100 = 오른쪽 끝
const int STEER_POT[STEER_POINTS] = {{{pots}}};
const int STEER_END_MARGIN = {v['steering.end_margin_pot']};
'''


def build(path=SOURCE):
    values, missing = load(path)
    text = '# 자동 생성 파일. 직접 고치지 말고 calibration/vehicle.yaml 을 고친 뒤 calibration/apply.py 를 실행하세요.\n'
    text += yaml.safe_dump(ros_params(values, missing), allow_unicode=True, sort_keys=False)
    return {ROS_OUT: text, INO_OUT: header(values, missing)}, missing


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--check', action='store_true')
    a = ap.parse_args()
    try:
        files, missing = build()
    except CalibrationError as e:
        sys.exit(f'값 오류: {e}')
    for path, text in files.items():
        rel = os.path.relpath(path, ROOT)
        if a.check:
            old = open(path, encoding='utf-8').read() if os.path.exists(path) else ''
            if old != text:
                sys.exit(f'{rel} 이 최신이 아닙니다. python3 calibration/apply.py 를 실행하세요')
        else:
            with open(path, 'w', encoding='utf-8') as fp:
                fp.write(text)
            print(f'만듦: {rel}')
    print(f'아직 임시값인 항목 {len(missing)}개' + (':' if missing else ''))
    for m in missing:
        print(f'  - {m}')
    if 'steering.angle_to_pot' in missing:
        print('조향 실측 전이라 펌웨어의 조향 위치 제어는 꺼져 있습니다.')


if __name__ == '__main__':
    main()
