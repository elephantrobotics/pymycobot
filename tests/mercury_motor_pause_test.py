import pytest

from pymycobot.close_loop import CloseLoop
from pymycobot.common import DataProcessor, ProtocolCode
from pymycobot.mercury import Mercury
from pymycobot.mercury_api import MercuryCommandGenerator
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("status", [0, 1])
def test_motor_pause_reply(monkeypatch, robot_class, status):
    robot = object.__new__(robot_class)
    monkeypatch.setattr(CloseLoop, "_mesg", lambda self, genre, *args, **kwargs: (bytearray([status]), 1))
    assert robot.is_motor_pause() == status


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
def test_motor_pause_command_frame(robot_class):
    robot = object.__new__(robot_class)
    robot._mesg = lambda genre, *args: DataProcessor._mesg(robot, genre, *args)[0]
    frame = robot.is_motor_pause()
    assert frame[:4] == [0xFE, 0xFE, 3, ProtocolCode.IS_MOTOR_PAUSE]
    assert frame[4:] == robot.crc_check(frame[:4])
