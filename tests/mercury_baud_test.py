import pytest

from pymycobot.common import DataProcessor, ProtocolCode
from pymycobot.close_loop import CloseLoop
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("baud,payload", [
    (115200, [0x00, 0x01, 0xC2, 0x00]),
    (1000000, [0x00, 0x0F, 0x42, 0x40]),
])
def test_tool_serial_set_baud_frame(robot_class, baud, payload):
    robot = object.__new__(robot_class)
    frames = []
    def capture(genre, *args):
        frame = DataProcessor._mesg(robot, genre, *args)[0]
        frames.append(frame)
        return 1
    robot._mesg = capture

    assert robot.tool_serial_set_baud(baud) == 1
    frame = frames[0]

    assert frame[:8] == [0xFE, 0xFE, 7, ProtocolCode.TOOL_SERIAL_SET_BAUD] + payload
    assert frame[8:] == robot.crc_check(frame[:8])
    assert len(frames) == 2
    assert frames[1][:4] == [0xFE, 0xFE, 3, ProtocolCode.TOOL_SERIAL_READY]
    assert frames[1][4:] == robot.crc_check(frames[1][:4])


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("failure", [0, -1, None])
def test_baud_failure_still_sends_ready(robot_class, failure):
    robot = object.__new__(robot_class)
    commands = []
    def send(genre, *args):
        commands.append(genre)
        return failure if genre == ProtocolCode.TOOL_SERIAL_SET_BAUD else 1
    robot._mesg = send
    assert robot.tool_serial_set_baud() == 1
    assert commands == [ProtocolCode.TOOL_SERIAL_SET_BAUD, ProtocolCode.TOOL_SERIAL_READY]


@pytest.mark.parametrize("ready_result", [0, 1, None])
def test_baud_returns_ready_result(ready_result):
    robot = object.__new__(Mercury)
    robot._mesg = lambda genre, *args: 1 if genre == ProtocolCode.TOOL_SERIAL_SET_BAUD else ready_result
    assert robot.tool_serial_set_baud() == ready_result


@pytest.mark.parametrize("genre", [ProtocolCode.TOOL_SERIAL_SET_BAUD, ProtocolCode.TOOL_SERIAL_READY])
@pytest.mark.parametrize("status", [0, 1])
def test_baud_and_ready_parse_single_byte_reply(monkeypatch, genre, status):
    robot = object.__new__(Mercury)
    monkeypatch.setattr(CloseLoop, "_mesg", lambda self, *args, **kwargs: (bytearray([status]), 1))
    assert robot._mesg(genre) == status
