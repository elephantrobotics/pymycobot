import pytest

from pymycobot.common import DataProcessor, ProtocolCode
from pymycobot.error import MercuryDataException, calibration_parameters
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("timeout,payload", [(1000, [0x03, 0xE8]), (10000, [0x27, 0x10])])
def test_timeout_frame(robot_class, timeout, payload):
    robot = object.__new__(robot_class)
    robot.calibration_parameters = calibration_parameters
    robot._mesg = lambda genre, *args: DataProcessor._mesg(robot, genre, *args)[0]
    frame = robot.tool_serial_set_timeout(timeout)
    assert frame[:6] == [0xFE, 0xFE, 5, ProtocolCode.TOOL_SERIAL_SET_TIME_OUT] + payload
    assert frame[6:] == robot.crc_check(frame[:6])


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("timeout", [999, 10001, 1000.5, "1000"])
def test_invalid_timeout_is_not_sent(robot_class, timeout):
    robot = object.__new__(robot_class)
    robot.calibration_parameters = calibration_parameters
    robot._mesg = lambda *args: pytest.fail("invalid timeout was sent")
    with pytest.raises(MercuryDataException):
        robot.tool_serial_set_timeout(timeout)


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
def test_timeout_default_is_ten_seconds(robot_class):
    robot = object.__new__(robot_class)
    robot.calibration_parameters = calibration_parameters
    robot._mesg = lambda genre, *args: (genre, args)
    assert robot.tool_serial_set_timeout() == (ProtocolCode.TOOL_SERIAL_SET_TIME_OUT, (0x27, 0x10))
