"""자율주행 허가 판단 (ROS 없이 시험 가능).

키보드 노드는 auto/enable 을 초당 20회 계속 보냅니다. 이 신호가 끊기면 비상 정지(space)도 할 수 없으므로
자율주행을 끕니다. 한 번 끊긴 뒤에는 '꺼짐'을 받은 다음 다시 '켜짐'을 받아야 켜집니다.
(멈춰 있던 키보드 노드가 되살아나면서 차가 갑자기 출발하는 일을 막기 위함)
"""


class AutoGate:
    def __init__(self, timeout_s=0.5):
        self.timeout = float(timeout_s)
        self.on = False
        self.blocked = False     # 신호가 끊겨 꺼진 상태. '꺼짐'을 받으면 풀림
        self.last = 0.0

    def message(self, enable, now):
        """auto/enable 을 받았을 때."""
        self.check(now)          # 늦게 온 '켜짐'이 끊김을 덮어쓰지 않게 먼저 확인
        self.last = now
        if not enable:
            self.on = False
            self.blocked = False
        elif not self.blocked:
            self.on = True

    def check(self, now):
        """주기마다 호출. 신호가 끊겨 방금 꺼졌으면 True."""
        if self.on and now - self.last > self.timeout:
            self.on = False
            self.blocked = True
            return True
        return False

    def touch(self, now):
        """우리 쪽이 멈춰 있어서(시리얼 재연결 대기) 신호를 못 읽은 시간은 끊김으로 세지 않음."""
        self.last = now
