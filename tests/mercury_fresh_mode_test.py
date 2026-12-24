from types import SimpleNamespace

import pytest

import pymycobot.close_loop as close_loop
from pymycobot.common import ProtocolCode
from pymycobot.mercury import Mercury
from pymycobot.mercury_api import MercuryCommandGenerator
from pymycobot.mercurysocket import MercurySocket
from pymycobot.mercury_arms_socket import MercuryArmsSocket


class MercurySubclass(Mercury):
    pass


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket, MercuryArmsSocket, MercurySubclass])
@pytest.mark.parametrize("reply", [True, False])
def test_fresh_mode_wait(monkeypatch, robot_class, reply):
    robot = object.__new__(robot_class)
    MercuryCommandGenerator.__init__(robot)
    sent = []
    robot._send_command = lambda genre, command: sent.append(genre)
    robot.is_moving = lambda: pytest.fail("unexpected movement query")
    clock = [0.0]

    def sleep(_):
        clock[0] += 0.01
        if reply and clock[0] >= 4.5 and not robot.read_command:
            robot.read_command.append(([0xFE, 0xFE, 5, ProtocolCode.SET_FRESH_MODE, 0xFF, 1, 0, 0], clock[0]))

    monkeypatch.setattr(close_loop, "time", SimpleNamespace(time=lambda: clock[0], sleep=sleep))
    result = robot.set_fresh_mode(1)
    assert sent == [ProtocolCode.SET_FRESH_MODE]
    if reply:
        assert result == 1
        assert 4.5 <= clock[0] < 5
    else:
        assert result == -1
        assert 5 <= clock[0] < 5.02
