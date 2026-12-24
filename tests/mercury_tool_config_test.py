import pytest

from pymycobot.close_loop import CloseLoop
from pymycobot.common import DataProcessor, ProtocolCode
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("payload,expected", [
    (bytes.fromhex("00 0f 42 40 27 10"), [1000000, 10000]),
    (bytes.fromhex("00 01 c2 00 03 e8"), [115200, 1000]),
])
def test_tool_config_reply(monkeypatch, robot_class, payload, expected):
    robot = object.__new__(robot_class)
    monkeypatch.setattr(CloseLoop, "_mesg", lambda self, genre, *args, **kwargs: (payload, len(payload)))
    assert robot.get_tool_config() == expected


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
def test_tool_config_frame(robot_class):
    robot = object.__new__(robot_class)
    robot._mesg = lambda genre, *args, **kwargs: DataProcessor._mesg(robot, genre, *args, **kwargs)[0]
    frame = robot.get_tool_config()
    assert frame[:4] == [0xFE, 0xFE, 3, 0xBA]
    assert frame[4:] == robot.crc_check(frame[:4])
