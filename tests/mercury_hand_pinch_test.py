from unittest.mock import Mock

import pytest

from pymycobot.common import FingerGripper, ProtocolCode
from pymycobot.error import calibration_parameters
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("idle_flag", [None, 1])
def test_pinch_uses_requested_gripper_id(robot_class, idle_flag):
    robot = object.__new__(robot_class)
    robot.calibration_parameters = calibration_parameters
    robot._mesg = Mock(return_value=1)
    assert robot.set_hand_gripper_pinch_action_speed_consort(2, 3, idle_flag, gripper_id=20) == 1
    args = [ProtocolCode.MERCURY_SET_TOQUE_GRIPPER, 20,
            [FingerGripper.SET_HAND_GRIPPER_PINCH_ACTION_SPEED_CONSORT], 2, 3]
    if idle_flag is not None:
        args.append(idle_flag)
    robot._mesg.assert_called_once_with(*args, has_replay=True)


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
def test_get_angles_uses_requested_gripper_id(robot_class):
    robot = object.__new__(robot_class)
    robot._mesg = Mock(return_value=[0] * 6)
    assert robot.get_hand_gripper_angles(gripper_id=20) == [0] * 6
    robot._mesg.assert_called_once_with(
        ProtocolCode.MERCURY_GET_TOQUE_GRIPPER, 20,
        [FingerGripper.GET_HAND_ALL_ANGLES], [0], has_replay=True
    )
