from unittest.mock import Mock

import pytest

from pymycobot.error import MercuryDataException, calibration_parameters
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("joint_id,lower,upper", [(11, -55, 0), (12, -70, 220), (13, -160, 160)])
def test_single_joint_angle_boundaries(robot_class, joint_id, lower, upper):
    robot = object.__new__(robot_class)
    robot.calibration_parameters = calibration_parameters
    robot._mesg = Mock(return_value=1)
    for angle in (lower, upper):
        assert robot.send_angle(joint_id, angle, 30) == 1
    for angle in (lower - 1, upper + 1):
        with pytest.raises(MercuryDataException):
            robot.send_angle(joint_id, angle, 30)
    assert robot._mesg.call_count == 2
