"""노트북 <-> 아두이노(cle53_drive.ino) 시리얼 약속 (115200bps, 한 줄 = 한 메시지, 끝은 '\\n').

노트북 -> 아두이노
  C,<steer>,<left>,<right>   주행 명령. steer -100~100(+ 오른쪽), left/right -255~255(+ 전진)
  M,<pwm>                    조향모터 직접 구동(보정용). -255~255
  P                          상태 즉시 1회 보고
아두이노 -> 노트북 (초당 20회)
  S,<pot>,<steer_target_pot>,<us1>,...,<us6>,<flags>
     pot: 조향 회전 센서 값(0~1023), us: cm(-1 = 반사 없음)
     flags: 1 = 워치독 정지, 2 = 조향 미보정, 4 = 조향 센서 이상
명령은 0.3초 안에 다시 와야 합니다. 끊기면 아두이노가 스스로 멈춥니다.
"""
from dataclasses import dataclass, field
from typing import List

US_NAMES = ['front_left', 'front_right', 'left', 'right', 'rear_left', 'rear_right']


def clamp_int(v, lo, hi):
    return int(max(lo, min(hi, round(v))))


def encode_drive(steer, left, right):
    return f'C,{clamp_int(steer, -100, 100)},{clamp_int(left, -255, 255)},{clamp_int(right, -255, 255)}\n'


def encode_steer_raw(pwm):
    return f'M,{clamp_int(pwm, -255, 255)}\n'


@dataclass
class State:
    pot: int = -1
    pot_target: int = -1
    us_cm: List[int] = field(default_factory=lambda: [-1] * 6)
    flags: int = 0

    @property
    def watchdog(self) -> bool:
        return bool(self.flags & 1)

    @property
    def uncalibrated(self) -> bool:
        return bool(self.flags & 2)

    @property
    def pot_fault(self) -> bool:
        return bool(self.flags & 4)


def decode_state(line):
    """'S,...' 한 줄 -> State. 형식이 틀리면 None."""
    line = line.strip()
    if not line.startswith('S,'):
        return None
    parts = line.split(',')
    if len(parts) != 10:
        return None
    try:
        vals = [int(x) for x in parts[1:]]
    except ValueError:
        return None
    return State(pot=vals[0], pot_target=vals[1], us_cm=vals[2:8], flags=vals[8])
