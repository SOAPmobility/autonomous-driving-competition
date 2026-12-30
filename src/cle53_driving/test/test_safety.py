"""실행: cd ~/SOAP/src/cle53_driving && python3 -m pytest -p no:anyio test"""
import pytest
from cle53_driving.core.protocol import decode_state
from cle53_driving.core.safety import AutoGate


def test_신호가_이어지면_유지되고_끊기면_꺼짐():
    g = AutoGate(0.5)
    for i in range(20):
        g.message(True, i * 0.05)
        assert not g.check(i * 0.05)
    assert g.on
    assert g.check(0.95 + 0.6) and not g.on
    assert not g.check(2.0)          # 알림은 한 번만


def test_끊긴_뒤에는_껐다_켜야_다시_켜짐():
    g = AutoGate(0.5)
    g.message(True, 0.0)
    g.message(True, 3.0)             # check 보다 메시지가 먼저 와도 끊김으로 봄
    assert not g.on
    g.message(True, 3.05)
    assert not g.on
    g.message(False, 3.1)
    g.message(True, 3.15)
    assert g.on


@pytest.mark.parametrize('flags,problem', [(0, False), (1, False), (2, True), (4, True), (7, True)])
def test_조향_상태_비트(flags, problem):
    st = decode_state(f'S,512,512,-1,-1,-1,-1,-1,-1,{flags}')
    assert bool(st.steer_problem) == problem
    assert st.watchdog == bool(flags & 1)
