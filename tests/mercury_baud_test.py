import pytest

from pymycobot.common import DataProcessor, ProtocolCode
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("baud,payload", [
    (115200, [0x00, 0x01, 0xC2, 0x00]),
    (1000000, [0x00, 0x0F, 0x42, 0x40]),
])
def test_tool_serial_set_baud_frame(robot_class, baud, payload):
    robot = object.__new__(robot_class)
    robot._mesg = lambda genre, *args: DataProcessor._mesg(robot, genre, *args)[0]

    frame = robot.tool_serial_set_baud(baud)

    assert frame[:8] == [0xFE, 0xFE, 7, ProtocolCode.TOOL_SERIAL_SET_BAUD] + payload
    assert frame[8:] == robot.crc_check(frame[:8])
