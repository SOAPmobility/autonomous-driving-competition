// 자동 생성 파일. 직접 고치지 말고 calibration/vehicle.yaml 을 고친 뒤 calibration/apply.py 를 실행하세요.
#pragma once
// 조향 실측 전이면 false: 조향모터가 위치 제어로 움직이지 않음 (M 명령으로만 짧게 구동)
const bool STEER_CALIBRATED = false;
const int STEER_POINTS = 3;
const int STEER_CMD[STEER_POINTS] = {-100, 0, 100};   // -100 = 왼쪽 끝, 0 = 가운데, +100 = 오른쪽 끝
const int STEER_POT[STEER_POINTS] = {300, 512, 700};
const int STEER_END_MARGIN = 15;
