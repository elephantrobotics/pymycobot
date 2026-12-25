# coding=utf-8
import functools
import math
import os
import socket
import traceback
import re

from pymycobot.robot_info import RobotLimit
# In order to adapt to the atom side, ID of 0-5 or 1-6 are allowed.
# In order to support end control, ID 7 is allowed.
MIN_ID = 0
MAX_ID = 7
MAX_BASIC_I2C_DATA_LEN = 0x20

# In fact, most joints cannot reach plus or minus 180 angles.
# There may be a value greater than 180 when reading the angle,
# and the maximum and minimum values are expanded for compatibility.
MIN_ANGLE = -190.0
MAX_ANGLE = 190.0


class MyCobotDataException(Exception):
    pass


class MercuryDataException(Exception):
    pass


class MyAgvDataException(Exception):
    pass


class MechArmDataException(Exception):
    pass


class MyArmDataException(Exception):
    pass


class MyArmMDataException(Exception):
    pass


class MyArmCDataException(Exception):
    pass


class MyArmMControlException(Exception):
    pass


class UltraArmDataException(Exception):
    pass


class MyPalletizerDataException(Exception):
    pass


class MyPalletizer260DataException(Exception):
    pass


class MyBuddyDataException(Exception):
    pass


class MyCobot280DataException(Exception):
    pass


class MyCobot320DataException(Exception):
    pass

class MercuryRobotException(Exception):
    pass

class MyCobot630ProDataException(Exception):
    pass

class MyCobotPro450DataException(Exception):
    pass

class ultraArmP340DataException(Exception):
    pass

class ultraArmP1DataException(Exception):
    pass

def check_boolean(b):
    if b != 0 and b != 1:
        raise MyCobotDataException("This parameter needs to be 0 or 1")


def check_gripper_pid_value(value, exception_class, class_name):
    pid_str = ["p", "i", "d"]
    for i, v in enumerate(value):
        if not (0 <= v <= 254):
            raise exception_class(
                "The PID value for {} needs to be 0 ~ 254, but received the {} is {}".format(class_name, pid_str[i], v)
            )


def check_rgb_value(value, exception_class, class_name):
    rgb_str = ["r", "g", "b"]
    for i, v in enumerate(value):
        if not (0 <= v <= 255):
            raise exception_class(
                "The RGB value for {} needs to be 0 ~ 255, but received the {} is {}".format(class_name, rgb_str[i], v)
            )


def check_value_type(parameter, value_type, exception_class, _type):
    if isinstance(_type, tuple):

        if value_type not in _type:
            raise exception_class(
                "The acceptable parameter {} should be one of {}, but the received {}".format(parameter, _type, value_type))
    else:
        if value_type is not _type:
            raise exception_class(
                "The acceptable parameter {} should be an {}, but the received {}".format(parameter, _type, value_type))


def check_coords(parameter_name, value, robot_limit, class_name, exception_class, serial_port=None):
    if not isinstance(value, list):
        raise exception_class("`{}` must be a list, but the received {}".format(parameter_name, type(value)))
    if len(value) != 6:
        raise exception_class(
            "The length of `{}` must be 6, but the received length is {}".format(parameter_name, len(value)))
    if serial_port:
        if serial_port == "/dev/left_arm":
            min_coord = robot_limit[class_name]["left_coords_min"]
            max_coord = robot_limit[class_name]["left_coords_max"]
        elif serial_port == "/dev/right_arm":
            min_coord = robot_limit[class_name]["right_coords_min"]
            max_coord = robot_limit[class_name]["right_coords_max"]
        else:
            min_coord = robot_limit[class_name]["coords_min"]
            max_coord = robot_limit[class_name]["coords_max"]
    else:
        min_coord = robot_limit[class_name]["coords_min"]
        max_coord = robot_limit[class_name]["coords_max"]
    for idx, coord in enumerate(value):
        if not min_coord[idx] <= coord <= max_coord[idx]:
            raise exception_class(
                "Has invalid coord value, error on index {0}, received {3}, but coord should be {1} ~ {2}.".format(
                    idx, min_coord[idx], max_coord[idx], coord))

def check_world_tool_coords(parameter_name, value, exception_class):
    if not isinstance(value, list):
        raise exception_class("`{}` must be a list, but the received {}".format(parameter_name, type(value)))
    if len(value) != 6:
        raise exception_class(
            "The length of `{}` must be 6, but the received length is {}".format(parameter_name, len(value)))

    min_coord = [-1000, -1000, -1000, -180, -180, -180]
    max_coord = [1000, 1000, 1000, 180, 180, 180]
    for idx, coord in enumerate(value):
        if not min_coord[idx] <= coord <= max_coord[idx]:
            raise exception_class(
                "Has invalid coord value, error on index {0}, received {3}, but coord should be {1} ~ {2}.".format(
                    idx, min_coord[idx], max_coord[idx], coord))


def check_angles(angle_value, robot_limit, class_name, exception_class):
    # Check if angle_value is a list
    if not isinstance(angle_value, list):
        raise exception_class("`angles` must be a list, but the received {}".format(type(angle_value)))
    # Check angles
    if len(angle_value) != 6:
        raise exception_class("The length of `angles` must be 6, but received length is {}".format(len(angle_value)))
    for idx, angle in enumerate(angle_value):
        if not robot_limit[class_name]["angles_min"][idx] <= angle <= robot_limit[class_name]["angles_max"][idx]:
            raise exception_class(
                "Has invalid angle value, error on index {0}. Received {3} but angle should be {1} ~ {2}.".format(
                    idx, robot_limit[class_name]["angles_min"][idx], robot_limit[class_name]["angles_max"][idx], angle))


def check_0_or_1(parameter, value, range_data, value_type, exception_class, _type):
    check_value_type(parameter, value_type, exception_class, _type)
    if value not in range_data:
        error = "The data supported by parameter {} is ".format(parameter)
        len_data = len(range_data)
        for idx in range(len_data):
            error += str(range_data[idx])
            if idx != len_data - 1:
                error += " or "
        error += ", but the received value is {}".format(value)
        raise exception_class(error)


def check_id(value, id_list, exception_class):
    raise exception_class(
        "The joint_id not right, should be in {0}, but received {1}.".format(
        id_list, value
        )
    )


def public_check(parameter_list, kwargs, robot_limit, class_name, exception_class):
    for parameter in parameter_list[1:]:
        value = kwargs.get(parameter, None)
        value_type = type(value)
        if parameter == 'id' and value not in robot_limit[class_name][parameter]:
            check_id(value, robot_limit[class_name][parameter], exception_class)
        elif parameter == 'rgb':
            check_rgb_value(value, exception_class, class_name)
        elif parameter == 'value':
            check_value_type(parameter, value_type, exception_class, int)
            if value < 0 or value > 4096:
                raise exception_class(
                    "The range of {} is 0 ~ 4096, but the received value is {}".format(parameter, value))
        elif parameter == 'pin_mode':
            check_value_type(parameter, value_type, exception_class, int)
            if value not in [0, 1, 2]:
                raise exception_class(
                    "The data supported by parameter {} is 0 or 1 or 2, but the received value is {}".format(parameter,
                                                                                                             value))
        elif parameter == 'pin_signal':
            check_0_or_1(parameter, value, [0, 1], value_type, exception_class, int)
        elif parameter == 'speed':
            check_value_type(parameter, value_type, exception_class, int)
            if not 1 <= value <= 100:
                raise exception_class(
                    "speed value not right, should be 1 ~ 100, the received speed is %s"
                    % value
                )
        elif parameter == 'flag':
            check_0_or_1(parameter, value, [0, 1, 254], value_type, exception_class, int)
        elif parameter == 'gripper_type':
            check_0_or_1(parameter, value, [1, 3, 4], value_type, exception_class, int)
        elif parameter == '_type_1':
            check_0_or_1(parameter, value, [1, 2, 3, 4], value_type, exception_class, int)
            # if value not in [0, 1, 10]:
            #     raise exception_class("The data supported by parameter {} is 0 or 1 or 10, but the received value is {}".format(parameter, value))
        elif parameter == 'gripper_value':
            check_value_type(parameter, value_type, exception_class, int)
            if value < 0 or value > 100:
                raise exception_class(
                    "The range of {} is 0 ~ 100, but the received value is {}".format(parameter, value))
        elif parameter in ['account', 'password']:
            check_value_type(parameter, value_type, exception_class, str)
        # TODO 280/320共用MyCobot，无法进行数据限位
        # elif parameter == 'coords':
        #     check_coords(value, robot_limit, class_name, exception_class)
        elif parameter in ['rftype', 'move_type', 'end', 'is_linear', 'status', 'mode', 'direction', 'state', 'deceleration']:
            check_0_or_1(parameter, value, [0, 1], value_type, exception_class, int)
        elif parameter == 'acceleration':
            check_value_type(parameter, value_type, exception_class, int)
            if not 1 <= value <= 100:
                raise exception_class(
                    "{} value not right, should be 1 ~ 100, the received is {}".format(parameter, value)
                )
        elif parameter == "angles":
            check_angles(value, robot_limit, class_name, exception_class)
        elif parameter == 'angle':
            joint_id = kwargs.get('id', None)
            index = robot_limit[class_name]['id'][joint_id-1] - 1
            if value < robot_limit[class_name]["angles_min"][index] or value > robot_limit[class_name]["angles_max"][index]:
                raise exception_class(
                    "angle value not right, should be {0} ~ {1}, but received {2}".format(
                        robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index],
                        value
                    )
                )
        elif parameter == 'encoders':
            if "MyCobot" in class_name or "MechArm" in class_name:
                if len(value) != 6:
                    raise exception_class("The length of `encoders` must be 6.")
            elif class_name in ["MyPalletizer", "MyPalletizer260"]:
                if len(value) != 4:
                    raise exception_class("The length of `encoders` must be 4.")
            elif "MyArm" in class_name:
                if len(value) != 7:
                    raise exception_class("The length of `encoders` must be 7.")
            for data in value:
                data_type = type(data)
                check_value_type(parameter, data_type, exception_class, int)
                if data < 0 or data > 4096:
                    raise exception_class("The range of encoder is 0 ~ 4096, but the received value is {}".format(data))
        elif parameter == 'speeds':
            if "MyCobot" in class_name or "MechArm" in class_name:
                if len(value) not in [6, 7]:
                    raise exception_class(
                        "The length of `speeds` must be 6. but the received value is {}".format(value))
            elif class_name in ["MyPalletizer", "MyPalletizer260"]:
                if len(value) != 4:
                    raise exception_class("The length of `speeds` must be 4.")
            elif "MyArm" in class_name:
                if len(value) != 7:
                    raise exception_class("The length of `speeds` must be 7.")
            for data in value:
                data_type = type(data)
                check_value_type(parameter, data_type, exception_class, int)
                if data < 1 or data > 6000:
                    raise exception_class("The range of speed is 1 ~ 6000, but the received value is {}".format(data))
        elif parameter in ['servo_id_pdi', 'encode_id']:
            check_value_type(parameter, value_type, exception_class, int)
            if "MyCobot" in class_name or "MechArm" in class_name:
                if value < 1 or value > 7:
                    raise exception_class("The range of id is 1 ~ 6 or 7, but the received is {}".format(value))
            if class_name in ["MyPalletizer", "MyPalletizer260"]:
                if value < 1 or value > 4:
                    raise exception_class("The range of id is 1 ~ 4, but the received is {}".format(value))
            elif "MyArm" in class_name or "MyCobot" in class_name or "MechArm" in class_name:
                if value < 1 or value > 7:
                        raise exception_class("The range of joint_id is 1 ~ 7, but the received is {}".format(value))
        elif parameter == "torque":
            torque_min = 150
            torque_max = 980
            if value < torque_min or value > torque_max:
                raise exception_class(
                    "The range of torque is {} ~ {}, but the received is {}".format(torque_min, torque_max, value))
        elif parameter == "current":
            current_min = 1
            current_max = 500
            if value < current_min or value > current_max:
                raise exception_class(
                    "The range of current is {} ~ {}, but the received is {}".format(current_min, current_max, value))
        elif parameter == 'end_direction':
            check_0_or_1(parameter, value, [1, 2, 3], value_type, exception_class, int)
        elif parameter == "pin_no":
            if class_name in ["Mercury"]:
                check_0_or_1(parameter, value, [1, 2], value_type, exception_class, int)
            elif class_name in ["MyCobot320", "MyCobot320Socket"]:
                check_0_or_1(parameter, value, [1, 2], value_type, exception_class, int)
            elif class_name in ["MyPalletizer260", "MyPalletizerSocket"]:
                check_0_or_1(parameter, value, [19, 22, 23, 33, 39], value_type, exception_class, int)
        elif parameter == "pin_no_basic":
            if class_name in ["Mercury"]:
                check_0_or_1(parameter, value, [1, 2, 3, 4, 5, 6], value_type, exception_class, int)

def calibration_parameters(**kwargs):
    # with open(os.path.dirname(os.path.abspath(__file__))+"/robot_limit.json") as f:
    robot_limit = RobotLimit.robot_limit
    parameter_list = list(kwargs.keys())
    class_name = kwargs.get("class_name", None)
    if class_name in ["Mercury", "MercurySocket"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter == 'joint_id':
                if value not in robot_limit[class_name][parameter]:
                    check_id(value, robot_limit[class_name][parameter], MercuryDataException)
            elif parameter in ['angle', 'degree']:
                joint_id = kwargs.get('joint_id', None)
                if joint_id in [11,12,13]:
                    index = robot_limit[class_name]['joint_id'][joint_id-4] - 4
                else:
                    index = robot_limit[class_name]['joint_id'][joint_id-1] - 1
                if value < robot_limit[class_name]["angles_min"][index] or value > robot_limit[class_name]["angles_max"][index]:
                    raise MercuryDataException(
                        "angle value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index],
                            value
                        )
                    )
            elif parameter == 'angles':
                check_value_type(parameter, value_type, MercuryDataException, list)
                if len(value) not in [7]:
                    raise MercuryDataException("The length of `angles` must be 7.")
                for idx, angle in enumerate(value):
                    joint_id = idx+1
                    angle_min = robot_limit[class_name]["angles_min"][idx]
                    angle_max = robot_limit[class_name]["angles_max"][idx]
                    if angle < angle_min or angle > angle_max:
                        raise MercuryDataException(
                            "Joint {} angle value of {} exceeds the limit, with a limit range of {} ~ {}.".format(joint_id, angle, angle_min, angle_max)
                        )

            elif parameter == 'coord':
                
                index = kwargs.get('coord_id', None) - 1

                serial_port = kwargs.get('serial_port', None)
                print('serial_port:', serial_port)
                if serial_port == '/dev/left_arm':
                    min_coord = robot_limit[class_name]["left_coords_min"][index]
                    max_coord = robot_limit[class_name]["left_coords_max"][index]
                elif serial_port == "/dev/right_arm":
                    min_coord = robot_limit[class_name]["right_coords_min"][index]
                    max_coord = robot_limit[class_name]["right_coords_max"][index]
                else:
                    min_coord = robot_limit[class_name]["coords_min"][index]
                    max_coord = robot_limit[class_name]["coords_max"][index]

                if value < min_coord or value > max_coord:
                    raise MercuryDataException(
                        "The `coord` value of {} exceeds the limit, and the limit range is {} ~ {}".format(value, min_coord, max_coord))
            elif parameter == 'base_coord':
                coord_id = kwargs.get('coord_id', None)
                
                if isinstance(coord_id, int):
                    index = coord_id - 1
                    serial_port = kwargs.get('serial_port', None)
                    if serial_port == "/dev/left_arm":
                        min_coord = robot_limit[class_name]["left_coords_min"][index]
                        max_coord = robot_limit[class_name]["left_coords_max"][index]
                    elif serial_port == "/dev/right_arm":
                        min_coord = robot_limit[class_name]["right_coords_min"][index]
                        max_coord = robot_limit[class_name]["right_coords_max"][index]
                    else:
                        min_coord = robot_limit[class_name]["coords_min"][index]
                        max_coord = robot_limit[class_name]["coords_max"][index]
                    if value < min_coord or value > max_coord:
                        raise MercuryDataException(
                            "The `base_coord` value of {} exceeds the limit, and the limit coord is {} ~ {}".format(
                                value, min_coord, max_coord
                            )
                        )
            elif parameter in ['coords', 'base_coords']:
                serial_port = kwargs.get('serial_port', None)
                check_coords(parameter, value, robot_limit, class_name, MercuryDataException, serial_port)

            elif parameter == 'serial_baud':
                allowed = (115200, 230400, 460800, 921600, 1000000)
                if type(value) is not int or value not in allowed:
                    raise MercuryDataException("serial_baud must be one of {}, but received {}".format(allowed, value))
            elif parameter == 'speed':
                if not 1 <= value <= 100:
                    raise MercuryDataException(
                        "speed value not right, should be 1 ~ 100, the error speed is %s"
                        % value
                    )

            elif parameter == 'rgb':
                check_rgb_value(value, MercuryDataException, class_name)
            # if direction is not None:
            elif parameter in ['direction', 'flag', 'value']:
                if value not in [0, 1]:
                    raise MercuryDataException("{} only supports 0 or 1, but received {}".format(parameter, value))
            elif parameter in ['position_mode']:
                if value not in [0, 1, 2]:
                    raise MercuryDataException("{} only supports 0 or 1 or 2, but received {}".format(parameter, value))
            elif parameter == 'coord_id':
                if value < 1 or value > 6:
                    raise MercuryDataException("coord_id only supports 1 ~ 6, but received {}".format(value))

            elif parameter == 'solution_angle':
                if value > 90 or value < -90:
                    raise MercuryDataException("The angle range is -90° ~ 90°, but received {}".format(value))
            elif parameter == 'address':
                if value < 32 or value > 34:
                    raise MercuryDataException("The angle address is 32 ~ 34, but received {}".format(value))
            elif parameter == 'value':
                if value < 1 or value > 32000:
                    raise MercuryDataException("The angle value is 1 ~ 32000, but received {}".format(value))
            elif parameter == "servo_restore":
                if value not in [1, 2, 3, 4, 5, 6, 7, 13, 254]:
                    raise MercuryDataException(
                        "The joint_id should be in [1,2,3,4,5,6,7,13,254], but received {}".format(value))
            elif parameter == "data_len":
                if value < 1 or value > 45:
                    raise MercuryDataException(
                        "The parameter data_len data range only supports 1 ~ 45, but received {}".format(value))
            elif parameter == "max_time":
                if type(value) is not int or not 1000 <= value <= 10000:
                    raise MercuryDataException("The parameter max_time must be an integer from 1000 to 10000 ms, but received {}".format(value))
            elif parameter == "limit_mode":
                if value not in [1,2]:
                    raise MercuryDataException("The parameter {} only supports 1, 2, but received {}".format(parameter, value))
            elif parameter == "_type":
                if value not in [1,2,3,4]:
                    raise MercuryDataException("The parameter {} only supports 1, 2, 3, 4, but received {}".format(parameter, value))
            elif parameter == "axis":
                if value not in [1,2,3]:
                    raise MercuryDataException("The parameter {} only supports 1, 2, 3, but received {}".format(parameter, value))
            elif parameter == "threshold_value":
                if value < 50 or value > 250:
                    raise MercuryDataException("The parameter {} only supports 50 ~ 250, but received {}".format(parameter, value))
            elif parameter == "comp_value":
                if value < 0 or value > 250:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 250, but received {}".format(parameter, value))
            elif parameter == "shoot_value":
                if value < -300 or value > 300:
                    raise MercuryDataException("The parameter {} only supports -300 ~ 300, but received {}".format(parameter, value))
            elif parameter == "head_id":
                if value not in [11,12]:
                    raise MercuryDataException("The parameter {} only supports 11, 12, but received {}".format(parameter, value))
            elif parameter == "err_angle":
                if value < 0 or value > 5:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 5, but received {}".format(parameter, value))
            elif parameter == "r":
                if value < 0 or value > 655.5:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 655.5, but received {}".format(parameter, value))
            elif parameter == "rank":
                check_value_type(parameter, value_type, MercuryDataException, int)
                if value < 1 or value > 5:
                    raise MercuryDataException("The parameter {} only supports 1 ~ 5, but received {}".format(parameter, value))
            elif parameter == "move_rank":
                check_value_type(parameter, value_type, MercuryDataException, int)
                if value not in [0,1,2]:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 2, but received {}".format(parameter, value))
            elif parameter == 'rank_value':
                check_value_type(parameter, value_type, MercuryDataException, int)
                if not 1 <= value <= 100:
                    raise MercuryDataException("rank value not right, should be 1 ~ 100, the error rank value is {}".format(value))
            elif parameter == "move_type":
                if value not in [0, 1, 2, 3, 4]:
                    raise MercuryDataException("The parameter {} only supports 0 or 4, but received {}".format(parameter, value))
            elif parameter == "trajectory":
                if value not in [0,1,2,3,4]:
                    raise MercuryDataException("The parameter {} only supports [0,1,2,3,4], but received {}".format(parameter, value))
            elif parameter in ["gripper_id", "new_hand_id"]:
                if value < 1 or value > 254:
                    raise MercuryDataException("The parameter {} only supports 1 ~ 254, but received {}".format(parameter, value))
            elif parameter == "get_gripper_address":
                check_value_type(parameter, value_type, MercuryDataException, int)
                invalid_addresses = [3, 5, 7, 8, 9, 10, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 30, 31, 32, 36, 37,
                                     38, 39, 41, 43]
                if value < 1 or value > 44:
                    raise MercuryDataException("The parameter {} only supports 1 ~ 44, but received {}".format(parameter, value))
                if value in invalid_addresses:
                    raise MercuryDataException(
                        "'address' in {} cannot be one of the following values: {}, but the received value is {}".format(
                            parameter, invalid_addresses, value))
            elif parameter == "set_gripper_address":
                check_value_type(parameter, value_type, MercuryDataException, int)
                invalid_addresses = [1, 2, 4, 6, 7, 8, 9, 12, 14, 15, 16, 17, 18, 19, 20, 22, 24, 26, 28, 33, 34, 35,
                                     40, 42, 44]
                if value < 1 or value > 44:
                    raise MercuryDataException("The parameter {} only supports 1 ~ 44, but received {}".format(parameter, value))
                if value in invalid_addresses:
                    raise MercuryDataException(
                        "'address' in {} cannot be one of the following values: {}, but the received value is {}".format(
                            parameter, invalid_addresses, value))
            elif parameter == "gripper_address_value":
                check_value_type(parameter, value_type, MercuryDataException, int)
                address_id = kwargs.get('set_gripper_address', None)
                if address_id in [3]:
                    if value < 1 or value > 254:
                        raise MercuryDataException(
                            "The parameter {} only supports 1 ~ 254, but received {}".format(parameter, value))
                elif address_id in [5]:
                    if value < 0 or value > 5:
                        raise MercuryDataException(
                            "The parameter {} only supports 0 ~ 5, but received {}".format(parameter, value))
                elif address_id in [10]:
                    if value not in [0, 1]:
                        raise MercuryDataException("{} only supports 0 or 1, but received {}".format(parameter, value))
                elif address_id in [11, 27, 30, 31, 36, 41]:
                    if value < 0 or value > 100:
                        raise MercuryDataException(
                            "The parameter {} only supports 0 ~ 100, but received {}".format(parameter, value))
                elif address_id in [13]:
                    if value != 0:
                        raise MercuryDataException(
                            "The parameter {} only supports 0, but received {}".format(parameter, value))
                elif address_id in [21, 23]:
                    if value < 0 or value > 16:
                        raise MercuryDataException(
                            "The parameter {} only supports 0 ~ 16, but received {}".format(parameter, value))
                elif address_id in [25]:
                    if value < 0 or value > 254:
                        raise MercuryDataException(
                            "The parameter {} only supports 0 ~ 254, but received {}".format(parameter, value))
                elif address_id in [29]:
                    if value not in [0, 1, 16, 17]:
                        raise MercuryDataException(
                            "The parameter {} only supports 0 or 1 or 16 or 17, but received {}".format(parameter, value))
                elif address_id in [32]:
                    if value < 1 or value > 100:
                        raise MercuryDataException(
                            "The parameter {} only supports 1 ~ 100, but received {}".format(parameter, value))
                elif address_id in [43]:
                    if value < 100 or value > 300:
                        raise MercuryDataException(
                            "The parameter {} only supports 100 ~ 300, but received {}".format(parameter, value))
            elif parameter == "gripper_angle":
                if value < 0 or value > 100:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 100, but received {}".format(parameter, value))
            elif parameter == "gripper_angles":
                check_value_type(parameter, value_type, MercuryDataException, list)
                if len(value) != 6:
                    raise MercuryDataException("{}: 'gripper_angles' must contain exactly 6 values, but received {}.".format(class_name, len(value)))

                for i, angle in enumerate(value):
                    if not isinstance(angle, int):
                        raise MercuryDataException("{}: Value at position {} in 'gripper_angles' must be an integer, but received {}.".format(class_name, i + 1, angle))
                    if angle < 0 or angle > 100:
                        raise MercuryDataException("{}: Value {} at position {} in 'gripper_angles' is out of range (0 ~ 100).".format(class_name, angle, i + 1))
            elif parameter in ["min_pressure", "gripper_i", "gripper_p", "gripper_d"]:
                check_value_type(parameter, value_type, MercuryDataException, int)
                if value < 0 or value > 254:
                    raise MercuryDataException("The range of 'value' in {} is 0 ~ 254, but the received value is {}".format(parameter, value))
            elif parameter == "clockwise":
                check_value_type(parameter, value_type, MercuryDataException, int)
                if value < 0 or value > 16:
                    raise MercuryDataException("The range of 'value' in {} is 0 ~ 16, but the received value is {}".format(parameter, value))
            elif parameter == "torque":
                if value < 0 or value > 100:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 100, but received {}".format(parameter, value))
            elif parameter == "hand_id":
                if value < 1 or value > 6:
                    raise MercuryDataException("The parameter {} only supports 1 ~ 6, but received {}".format(parameter, value))
            elif parameter == 'pinch_mode':
                check_0_or_1(parameter, value, [0, 1, 2, 3], value_type, MercuryDataException, int)
            elif parameter == "pinch_pose":
                if value < 0 or value > 4:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 4, but received {}".format(parameter, value))
            elif parameter == "rank_mode":
                if value < 0 or value > 5:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 5, but received {}".format(parameter, value))
            elif parameter == "idle_flag":
                if value != 1:
                    raise MercuryDataException("The parameter {} only supports 1, but received {}".format(parameter, value))
            elif parameter in ['max_acc']:
                check_value_type(parameter, value_type, MercuryDataException, int)
                mode = kwargs.get('mode', None)
                if mode == 0:
                    if not (1 <= value <= 200):
                        raise MercuryDataException(
                            f"The parameter {parameter} only supports 1 ~ 200 (angle mode), but received {value}")
                elif mode == 1:
                    if not (1 <= value <= 400):
                        raise MercuryDataException(
                            f"The parameter {parameter} only supports 1 ~ 400 (coord mode), but received {value}")
            elif parameter in ['max_speed']:
                mode = kwargs.get('mode', None)
                check_value_type(parameter, value_type, MercuryDataException, int)
                if mode == 0:
                    if not (1 <= value <= 150):
                        raise MercuryDataException(
                            f"The parameter {parameter} only supports 1 ~ 150 (angle mode), but received {value}")
                elif mode == 1:
                    if not (1 <= value <= 200):
                        raise MercuryDataException(
                            f"The parameter {parameter} only supports 1 ~ 200 (coord mode), but received {value}")
            elif parameter == "pin_no":
                check_0_or_1(parameter, value, [1, 2], value_type, MercuryDataException, int)
            elif parameter == "pin_no_base":
                check_0_or_1(parameter, value, [1, 2, 3, 4, 5, 6], value_type, MercuryDataException, int)
            elif parameter == 'increment_angle':
                joint_id = kwargs.get('joint_id', None)
                if joint_id in [11,12,13]:
                    index = robot_limit[class_name]['joint_id'][joint_id-4] - 4
                else:
                    index = robot_limit[class_name]['joint_id'][joint_id - 1] - 1
                span = abs(robot_limit[class_name]["angles_max"][index] - robot_limit[class_name]["angles_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MercuryDataException("increment angle value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))

            elif parameter in ['increment_coord', 'base_increment_coord']:
                coord_id = kwargs.get('coord_id', None)
                index = robot_limit[class_name]['coord_id'][coord_id - 1] - 1  # Get the index based on the ID
                serial_port = kwargs.get('serial_port', None)
                if serial_port == "/dev/left_arm":
                    span = abs(robot_limit[class_name]["left_coords_max"][index] - robot_limit[class_name]["left_coords_min"][index])
                elif serial_port == "/dev/right_arm":
                    span = abs(robot_limit[class_name]["right_coords_max"][index] - robot_limit[class_name]["right_coords_min"][index])
                else:
                    span = abs(robot_limit[class_name]["coords_max"][index] - robot_limit[class_name]["coords_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MercuryDataException(
                        "Coordinate increment value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))
            elif parameter == "get_rank_mode":
                check_value_type(parameter, value_type, MercuryDataException, int)
                if value < 1 or value > 4:
                    raise MercuryDataException(
                        "The parameter {} only supports 1 ~ 4, but received {}".format(parameter, value))
            elif parameter == "set_fusion_rank_mode":
                if value < 0 or value > 4:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 4, but received {}".format(parameter, value))
            elif parameter == "set_fusion_value":
                if value < 0 or value > 10000:
                    raise MercuryDataException("The parameter {} only supports 0 ~ 10000, but received {}".format(parameter, value))
            else:
                public_check(parameter_list, kwargs, robot_limit, class_name, MercuryDataException)
    elif class_name == "MyAgv":
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            if parameter == 'rgb':
                check_rgb_value(value, MyAgvDataException, class_name)
            elif parameter == 'led_mode':
                if value not in [1, 2]:
                    raise MyAgvDataException("led mode only supports 1 or 2, but received is {}".format(value))
            elif parameter == 'direction_1':
                if value < 0 or value > 255:
                    raise MyAgvDataException(
                        "The range of direction_1 is 0 ~ 255, but the received value is {}".format(value))
            elif parameter == 'direction_2':
                if value < 0 or value > 255:
                    raise MyAgvDataException(
                        "The range of direction_2 is 0 ~ 255, but the received value is {}".format(value))
            elif parameter == 'direction_3':
                if value < 0 or value > 255:
                    raise MyAgvDataException(
                        "The range of direction_3 is 0 ~ 255, but the received value is {}".format(value))
            elif parameter == 'data':
                if value < 1 or value > 127:
                    raise MyAgvDataException(
                        "The range of {} is 1 ~ 127, but the received value is {}".format(parameter, value))

    elif class_name in ["MyCobot", "MyCobotSocket"]:
        public_check(parameter_list, kwargs, robot_limit, class_name, MyCobotDataException)
    elif class_name in ["MyCobot280", "MyCobot280Socket"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter == 'id' and value not in robot_limit[class_name][parameter]:
                check_id(value, robot_limit[class_name][parameter], MyCobot280DataException)
            elif parameter in ['coord_id']:
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value not in robot_limit[class_name][parameter]:
                    raise MyCobot280DataException(
                    "The coord_id not right, should be in {0}, but received {1}.".format([1, 2, 3, 4, 5, 6], value))
            elif parameter == 'servo_data_id' and value not in [1, 2, 3, 4, 5, 6, 7]:
                raise MyCobot280DataException(
                    "The id not right, should be in {0}, but received {1}.".format([1, 2, 3, 4, 5, 6, 7], value))
            elif parameter == 'address_id' and value in range(0, 5):
                raise MyCobot280DataException(
                    "The address_id is invalid: should not be in [0, 1, 2, 3, 4], but received {}.".format(value))
            elif parameter == 'get_pin_no':
                check_0_or_1(parameter, value, [19, 22], value_type, MyCobot280DataException, int)
            elif parameter == 'set_pin_no':
                check_0_or_1(parameter, value, [23, 33], value_type, MyCobot280DataException, int)
            elif parameter == 'rgb':
                check_rgb_value(value, MyCobot280DataException, class_name)
            elif parameter == 'value':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value < 0 or value > 4096:
                    raise MyCobot280DataException(
                        "The range of {} is 0 ~ 4096, but the received value is {}".format(parameter, value))
            elif parameter == 'pin_mode':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value not in [0, 1, 2]:
                    raise MyCobot280DataException(
                        "The data supported by parameter {} is 0 or 1 or 2, but the received value is {}".format(
                            parameter,
                            value))
            elif parameter == 'pin_signal':
                check_0_or_1(parameter, value, [0, 1], value_type, MyCobot280DataException, int)
            elif parameter == 'speed':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if not 1 <= value <= 100:
                    raise MyCobot280DataException(
                        "speed value not right, should be 1 ~ 100, the received speed is %s"
                        % value
                    )
            elif parameter == 'gripper_speed':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if not 0 <= value <= 100:
                    raise MyCobot280DataException(
                        "speed value not right, should be 0 ~ 100, the received speed is %s"
                        % value
                    )
            elif parameter in ['flag', 'pin_io_mode']:
                check_0_or_1(parameter, value, [0, 1], value_type, MyCobot280DataException, int)
            elif parameter == 'flag_gripper':
                check_0_or_1(parameter, value, [0, 1, 254], value_type, MyCobot280DataException, int)
            elif parameter == 'gripper_type':
                if value is not None:
                    check_0_or_1(parameter, value, [1, 3, 4], value_type, MyCobot280DataException, int)
            elif parameter == '_type_1':
                if value is not None:
                    check_0_or_1(parameter, value, [1, 2, 3, 4, 5], value_type, MyCobot280DataException, int)
            elif parameter == 'gripper_value':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value < 0 or value > 100:
                    raise MyCobot280DataException(
                        "The range of {} is 0 ~ 100, but the received value is {}".format(parameter, value))
            elif parameter in ['account', 'password']:
                check_value_type(parameter, value_type, MyCobot280DataException, str)
            elif parameter == 'coords':
                check_coords(parameter, value, robot_limit, class_name, MyCobot280DataException)
            elif parameter == 'tool_coords':
                if not isinstance(value, list):
                    raise MyCobot280DataException(
                        "`{}` must be a list, but the received {}".format(parameter, type(value)))
                if len(value) != 6:
                    raise MyCobot280DataException(
                        "The length of `{}` must be 6, but the received length is {}".format(parameter, len(value)))

                min_coord = robot_limit[class_name]["tool_coords_min"]
                max_coord = robot_limit[class_name]["tool_coords_max"]
                for idx, coord in enumerate(value):
                    if not min_coord[idx] <= coord <= max_coord[idx]:
                        raise MyCobot280DataException(
                            "Has invalid tool coord value, error on index {0}, received {3}, but tool coord should be {1} ~ {2}.".format(
                                idx, min_coord[idx], max_coord[idx], coord))
            elif parameter == 'world_coords':
                if not isinstance(value, list):
                    raise MyCobot280DataException(
                        "`{}` must be a list, but the received {}".format(parameter, type(value)))
                if len(value) != 6:
                    raise MyCobot280DataException(
                        "The length of `{}` must be 6, but the received length is {}".format(parameter, len(value)))

                min_coord = robot_limit[class_name]["world_coords_min"]
                max_coord = robot_limit[class_name]["world_coords_max"]
                for idx, coord in enumerate(value):
                    if not min_coord[idx] <= coord <= max_coord[idx]:
                        raise MyCobot280DataException(
                            "Has invalid world coord value, error on index {0}, received {3}, but world coord should be {1} ~ {2}.".format(
                                idx, min_coord[idx], max_coord[idx], coord))
            elif parameter in ['rftype', 'move_type', 'end', 'is_linear', 'status', 'mode', 'direction', 'position_id']:
                check_0_or_1(parameter, value, [0, 1], value_type, MyCobot280DataException, int)
            elif parameter == 'acceleration':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if not 1 <= value <= 100:
                    raise MyCobot280DataException(
                        "{} value not right, should be 1 ~ 100, the received is {}".format(parameter, value)
                    )
            elif parameter == "angles":
                check_angles(value, robot_limit, class_name, MyCobot280DataException)
            elif parameter == 'angle':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1
                if value < robot_limit[class_name]["angles_min"][index] or value > \
                        robot_limit[class_name]["angles_max"][
                            index]:
                    raise MyCobot280DataException(
                        "angle value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index],
                            value
                        )
                    )
            elif parameter == "radians":
                if not isinstance(value, list):
                    raise MyCobot280DataException("`angles` must be a list, but the received {}".format(type(value)))
                if len(value) not in [6]:
                    raise MyCobot280DataException("The length of `radians` must be 6, but received length is {}".format(len(value)))

                min_angle = robot_limit[class_name]["angles_min"]
                max_angle = robot_limit[class_name]["angles_max"]
                min_radian = [round(a * math.pi / 180, 3) for a in min_angle]
                max_radian = [round(a * math.pi / 180, 3) for a in max_angle]
                for idx, radian in enumerate(value):
                    if not min_radian[idx] <= radian <= max_radian[idx]:
                        raise MyCobot280DataException(
                            "Has invalid radian value, error on index {0}. Received {3} but radian should be {1} ~ {2}.".format(
                                idx, min_radian[idx], max_radian[idx], radian))
            elif parameter == 'coord':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1  # Get the index based on the ID
                if value < robot_limit[class_name]["coords_min"][index] or value > \
                        robot_limit[class_name]["coords_max"][index]:
                    raise MyCobot280DataException(
                        "Coordinate value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["coords_min"][index],
                            robot_limit[class_name]["coords_max"][index],
                            value
                        )
                    )
            elif parameter == 'encoder':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if not 0 <= value <= 4096:
                    raise MyCobot280DataException(f"The range of encoder is 0 ~ 4096, but the received value is {value}")
            elif parameter == 'encoders':

                if len(value) != 6:
                    raise MyCobot280DataException("The length of `encoders` must be 6.")
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyCobot280DataException, int)
                    if data < 0 or data > 4096:
                        raise MyCobot280DataException(
                            "The range of encoder is 0 ~ 4096, but the received value is {}".format(data))
            elif parameter == 'speeds':
                if len(value) not in [6, 7]:
                    raise MyCobot280DataException(
                        "The length of `speeds` must be 6. but the received value is {}".format(value))
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyCobot280DataException, int)
                    if data < 1 or data > 6000:
                        raise MyCobot280DataException(
                            "The range of speed is 1 ~ 6000, but the received value is {}".format(data))
            elif parameter in ['servo_id_pdi', 'get_encode_id']:
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value < 1 or value > 7:
                    raise MyCobot280DataException("The range of id is 1 ~ 6 or 7, but the received is {}".format(value))
            elif parameter in ['set_encode_id']:
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value < 1 or value > 6:
                    raise MyCobot280DataException("The range of id is 1 ~ 6, but the received is {}".format(value))
            elif parameter == "torque":
                torque_min = 150
                torque_max = 980
                if value < torque_min or value > torque_max:
                    raise MyCobot280DataException(
                        "The range of torque is {} ~ {}, but the received is {}".format(torque_min, torque_max, value))
            elif parameter == "current":
                current_min = 1
                current_max = 500
                if value < current_min or value > current_max:
                    raise MyCobot280DataException(
                        "The range of current is {} ~ {}, but the received is {}".format(current_min, current_max,
                                                                                         value))
            elif parameter == 'end_direction':
                check_0_or_1(parameter, value, [1, 2, 3], value_type, MyCobot280DataException, int)
            elif parameter == 'is_torque':
                if value is not None:
                    check_0_or_1(parameter, value, [0, 1], value_type, MyCobot280DataException, int)
            elif parameter == 'increment_angle':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1
                span = abs(robot_limit[class_name]["angles_max"][index] - robot_limit[class_name]["angles_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MyCobot280DataException("increment angle value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))

            elif parameter == 'increment_coord':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1  # Get the index based on the ID
                span = abs(robot_limit[class_name]["coords_max"][index] - robot_limit[class_name]["coords_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MyCobot280DataException(
                        "Coordinate increment value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))
            elif parameter == 'servo_id':
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value not in [1, 2, 3, 4, 5, 6, 254]:
                    raise MyCobot280DataException(
                        "The value supported by parameter {} is in [1, 2, 3, 4, 5, 6, 254], but the received value is {}".format(
                            parameter, value))
            elif parameter in ["pin_no_basic_input", "pin_no_basic_io_mode"]:
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value not in [2, 5, 21, 22, 26, 35, 36]:
                    raise MyCobot280DataException(
                        "The value supported by parameter {} is in [2, 5, 21, 22, 26, 35, 36], but the received value is {}".format(
                            parameter, value))
            elif parameter == "pin_no_basic_output":
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if value not in [2, 5, 21, 22, 26]:
                    raise MyCobot280DataException(
                        "The value supported by parameter {} is in [2, 5, 21, 22, 26], but the received value is {}".format(
                            parameter, value))
            elif parameter == "set_pin_no_basic_io_mode":
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                pin_io_mode = kwargs.get('pin_io_mode', None)
                if pin_io_mode == 1:
                    pin_no = [2, 5, 21, 22, 26]
                else:
                    pin_no = [2, 5, 21, 22, 26, 35, 36]
                if value not in pin_no:
                    raise MyCobot280DataException(
                        "The value supported by parameter {} is in {}, but the received value is {}".format(
                            parameter, pin_no, value))
            elif parameter == "i2c_addr":
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if not 0x00 <= value <= 0x7D:
                    raise MyCobot280DataException(
                        "The value supported by parameter {} is in 0x00 ~ 0x7D, but the received value is {}".format(
                            parameter, value))
            elif parameter == "i2c_reg":
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if not 0x0000 <= value <= 0xFFFF:
                    raise MyCobot280DataException(
                        "The value supported by parameter {} is in 0x0000 ~ 0xFFFF, but the received value is {}".format(
                            parameter, value))
            elif parameter == "i2c_len":
                check_value_type(parameter, value_type, MyCobot280DataException, int)
                if not 1 <= value <= MAX_BASIC_I2C_DATA_LEN:
                    raise MyCobot280DataException(
                        "The value supported by parameter {} is in 1 ~ {}, but the received value is {}".format(
                            parameter, MAX_BASIC_I2C_DATA_LEN, value))
            elif parameter == "i2c_data":
                check_value_type(parameter, value_type, MyCobot280DataException, list)
                if not 1 <= len(value) <= MAX_BASIC_I2C_DATA_LEN:
                    raise MyCobot280DataException(
                        "The length of parameter {} should be 1 ~ {}, but the received length is {}".format(
                            parameter, MAX_BASIC_I2C_DATA_LEN, len(value)))
                for data_byte in value:
                    if not isinstance(data_byte, int) or not 0 <= data_byte <= 255:
                        raise MyCobot280DataException(
                            "The value supported by parameter {} is in 0 ~ 255, but the received value is {}".format(
                                parameter, data_byte))
            else:
                public_check(parameter_list, kwargs, robot_limit, class_name, MyCobot280DataException)
    elif class_name in ["MyCobot320", "MyCobot320Socket"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            limit_info = robot_limit[class_name]
            value_type = type(value)
            if parameter == 'id' and value not in robot_limit[class_name][parameter]:
                check_id(value, robot_limit[class_name][parameter], MyCobot320DataException)
            elif parameter in ("servo_id", "joint_id", "coord_id") and value not in limit_info[parameter]:
                raise ValueError(
                    f"The {parameter} not right, should be in {limit_info[parameter]}, but received {value}.")
            elif parameter == 'servo_data_id' and value not in [1, 2, 3, 4, 5, 6, 7]:
                raise MyCobot320DataException(
                    "The id not right, should be in {0}, but received {1}.".format([1, 2, 3, 4, 5, 6, 7], value))
            elif parameter == 'address_id' and value in range(0, 5):
                raise MyCobot320DataException("The address_id is invalid: should not be in [0, 1, 2, 3, 4], but received {}.".format(value))
            elif parameter == 'get_pin_no':
                check_0_or_1(parameter, value, [19, 22], value_type, MyCobot320DataException, int)
            elif parameter == 'set_pin_no':
                check_0_or_1(parameter, value, [23, 33], value_type, MyCobot320DataException, int)
            elif parameter == 'rgb':
                check_rgb_value(value, MyCobot320DataException, class_name)
            elif parameter == 'value':
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 0 or value > 4096:
                    raise MyCobot320DataException("The range of {} is 0 ~ 4096, but the received value is {}".format(parameter, value))
            elif parameter == 'pin_mode':
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value not in [0, 1, 2]:
                    raise MyCobot320DataException("The data supported by parameter {} is 0 or 1 or 2, but the received value is {}".format(parameter, value))
            elif parameter == 'pin_signal':
                check_0_or_1(parameter, value, [0, 1], value_type, MyCobot320DataException, int)
            elif parameter == 'speed':
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if not 1 <= value <= 100:
                    raise MyCobot320DataException("speed value not right, should be 1 ~ 100, the received speed is %s" % value)
            elif parameter == 'flag':
                check_0_or_1(parameter, value, [0, 1], value_type, MyCobot320DataException, int)
            elif parameter == 'gripper_type':
                check_0_or_1(parameter, value, [1, 3, 4], value_type, MyCobot320DataException, int)
            elif parameter == '_type_1':
                check_0_or_1(parameter, value, [1, 2, 3, 4], value_type, MyCobot320DataException, int)
            elif parameter == 'gripper_value':
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 0 or value > 100:
                    raise MyCobot320DataException("The range of {} is 0 ~ 100, but the received value is {}".format(parameter, value))
            elif parameter in ['account', 'password']:
                check_value_type(parameter, value_type, MyCobot320DataException, str)
            elif parameter == 'coords':
                check_coords(parameter, value, robot_limit, class_name, MyCobot320DataException)
            elif parameter in ['rftype', 'move_type', 'end', 'is_linear', 'status', 'mode', 'direction', 'position_id']:
                check_0_or_1(parameter, value, [0, 1], value_type, MyCobot320DataException, int)
            elif parameter == 'acceleration':
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if not 1 <= value <= 100:
                    raise MyCobot320DataException("{} value not right, should be 1 ~ 100, the received is {}".format(parameter, value))
            elif parameter == "angles":
                check_angles(value, robot_limit, class_name, MyCobot320DataException)
            elif parameter == 'angle':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1
                if value < robot_limit[class_name]["angles_min"][index] or value > robot_limit[class_name]["angles_max"][index]:
                    raise MyCobot320DataException("angle value not right, should be {0} ~ {1}, but received {2}".format(robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index], value))
            elif parameter == 'coord':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1  # Get the index based on the ID

                if value < robot_limit[class_name]["coords_min"][index] or value > robot_limit[class_name]["coords_max"][index]:
                    raise MyCobot320DataException("Coordinate value not right, should be {0} ~ {1}, but received {2}".format(robot_limit[class_name]["coords_min"][index], robot_limit[class_name]["coords_max"][index], value))
            elif parameter == 'encoder':
                if not 0 <= value <= 4096:
                    raise ValueError(f"The range of encoder is 0 ~ 4096, but the received value is {value}")
            elif parameter == 'encoders':
                if len(value) != 6:
                    raise MyCobot320DataException("The length of `encoders` must be 6.")
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyCobot320DataException, int)
                    if data < 0 or data > 4096:
                        raise MyCobot320DataException(
                            "The range of encoder is 0 ~ 4096, but the received value is {}".format(data))
            elif parameter == 'speeds':
                if len(value) not in [6, 7]:
                    raise MyCobot320DataException("The length of `speeds` must be 6. but the received value is {}".format(value))
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyCobot320DataException, int)
                    if data < 1 or data > 6000:
                        raise MyCobot320DataException("The range of speed is 1 ~ 6000, but the received value is {}".format(data))
            elif parameter in ['servo_id_pdi', 'set_encode_id']:
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 1 or value > 6:
                    raise MyCobot320DataException("The range of id is 1 ~ 6, but the received is {}".format(value))
            elif parameter in ['get_encode_id']:
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 1 or value > 7:
                    raise MyCobot320DataException("The range of id is 1 ~ 6 or 7, but the received is {}".format(value))
            elif parameter == "torque":
                torque_min = 150
                torque_max = 980
                if value < torque_min or value > torque_max:
                    raise MyCobot320DataException("The range of torque is {} ~ {}, but the received is {}".format(torque_min, torque_max, value))
            elif parameter == "current":
                current_min = 1
                current_max = 500
                if value < current_min or value > current_max:
                    raise MyCobot320DataException("The range of current is {} ~ {}, but the received is {}".format(current_min, current_max, value))
            elif parameter == 'end_direction':
                check_0_or_1(parameter, value, [1, 2, 3], value_type, MyCobot320DataException, int)
            elif parameter == "gripper_angle":
                gripper_id, gripper_angle = value
                if not isinstance(gripper_id, int) or not isinstance(gripper_angle, int):
                    raise MyCobot320DataException("Both 'gripper_id' and 'gripper_angle' in {} must be integers".format(parameter))
                if gripper_id < 1 or gripper_id > 254:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 254, but the received value is {}".format(parameter, gripper_id))
                if gripper_angle < 0 or gripper_angle > 100:
                    raise MyCobot320DataException("The range of 'gripper_angle' in {} is 0 ~ 100, but the received value is {}".format(parameter, gripper_angle))
            elif parameter == "gripper_id" or parameter == "set_id":
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 1 or value > 254:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 254, but the received value is {}".format(parameter, value))
            elif parameter == "torque_value":
                gripper_id, torque_value = value
                if not isinstance(gripper_id, int) or not isinstance(torque_value, int):
                    raise MyCobot320DataException("Both 'gripper_id' and 'torque_value' in {} must be integers".format(parameter))
                if gripper_id < 1 or gripper_id > 254:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 254, but the received value is {}".format(parameter, gripper_id))
                if torque_value < 0 or torque_value > 100:
                    raise MyCobot320DataException("The range of 'torque_value' in {} is 0 ~ 100, but the received value is {}".format(parameter, torque_value))

            elif parameter == "gripper_speed":
                gripper_id, speed = value
                if not isinstance(gripper_id, int) or not isinstance(speed, int):
                    raise MyCobot320DataException("Both 'gripper_id' and 'speed' in {} must be integers".format(parameter))
                if gripper_id < 1 or gripper_id > 254:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 254, but the received value is {}".format(parameter, gripper_id))
                if speed < 1 or speed > 100:
                    raise MyCobot320DataException("The range of 'speed' in {} is 1 ~ 100, but the received value is {}".format(parameter, speed))

            elif parameter == "set_gripper_args":
                if len(value) != 3:
                    raise ValueError(f"Expected 3 arguments, but got {len(value)}")
                gripper_id, address, data = value
                if not isinstance(gripper_id, int) or not isinstance(address, int) or not isinstance(data, int):
                    raise MyCobot320DataException(
                        "All arguments in {} must be integers".format(parameter))
                if gripper_id < 1 or gripper_id > 254:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 254, but the received value is {}".format(parameter, gripper_id))
                invalid_addresses = [1, 2, 4, 5, 6, 7, 8, 9, 12, 14, 15, 16, 17, 18, 19, 20, 22, 24, 26, 28, 33, 34, 35,
                                     40, 42, 44]
                if address < 1 or address > 44:
                    raise MyCobot320DataException("The range of 'address' in {} is 1 ~ 44, but the received value is {}".format(parameter, address))
                if address in invalid_addresses:
                    raise MyCobot320DataException("'address' in {} cannot be one of the following values: {}, but the received value is {}".format(parameter, invalid_addresses, address))
                # Process value according to address
                if address in [3]:
                    if data < 1 or data > 254:
                        raise MyCobot320DataException("Error in parameter '{}': The range of 'value' for address={} is 1 ~ 254, but the received value is {}".format(parameter, address, data))
                elif address in [43]:
                    if data < 100 or data > 300:
                        raise MyCobot320DataException("Error in parameter '{}': The range of 'value' for address={} is 100 ~ 300, but the received value is {}".format(parameter, address, data))
                elif address == 10:
                    if data not in [0, 1]:
                        raise MyCobot320DataException("Error in parameter '{}': Value for address={} must be 0 or 1, but the received value is {}".format(parameter, address, data))
                elif address in [25]:
                    if data < 0 or data > 254:
                        raise MyCobot320DataException("Error in parameter '{}': The range of 'value' for address={} is 0 ~ 254, but the received value is {}".format(parameter, address, data))
                elif address in [21, 23]:
                    if data < 0 or data > 16:
                        raise MyCobot320DataException("Error in parameter '{}': The range of 'value' for address={} is 0 ~ 16, but the received value is {}".format(parameter, address, data))
                elif address in[30, 31, 41]:
                    if data < 0 or data > 100:
                        raise MyCobot320DataException("Error in parameter '{}': The range of 'value' for address={} is 0 ~ 100, but the received value is {}".format(parameter, address, data))
                elif address == 29:
                    if data not in [0, 1, 16, 17]:
                        raise MyCobot320DataException("Error in parameter '{}': The range of 'value' for address={} is 0 or 1 or 16 or 17, but the received value is {}".format(parameter, address, data))
            elif parameter == "get_gripper_args":
                gripper_id, address = value
                if not isinstance(gripper_id, int) or not isinstance(address, int):
                    raise MyCobot320DataException(
                        "All arguments in {} must be integers".format(parameter))
                if gripper_id < 1 or gripper_id > 254:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 254, but the received value is {}".format(parameter, gripper_id))
                invalid_addresses = [3, 5, 6, 10, 11, 13, 15, 17, 19, 21, 23, 25, 27, 29, 30, 31, 32, 36, 37,
                                     38, 39, 41, 43]
                if address < 1 or address > 44:
                    raise MyCobot320DataException("The range of 'address' in {} is 1 ~ 44, but the received value is {}".format(parameter, address))
                if address in invalid_addresses:
                    raise MyCobot320DataException("'address' in {} cannot be one of the following values: {}, but the received value is {}".format(parameter, invalid_addresses, address))

            elif parameter == "gripper_joint_id":
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 1 or value > 6:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 6, but the received value is {}".format(parameter, value))
            elif parameter == "gripper_angles":
                if len(value) != 6:
                    raise MyCobot320DataException("{}: 'gripper_angles' must contain exactly 6 values, but received {}.".format(class_name, len(value)))

                for i, angle in enumerate(value):
                    if not isinstance(angle, int):
                        raise MyCobot320DataException("{}: Value at position {} in 'gripper_angles' must be an integer, but received {}.".format(class_name, i + 1, angle))
                    if angle < 0 or angle > 100:
                        raise MyCobot320DataException("{}: Value {} at position {} in 'gripper_angles' is out of range (0 ~ 100).".format(class_name, angle, i + 1))
            elif parameter == 'pinch_mode':
                check_0_or_1(parameter, value, [0, 1, 2, 3], value_type, MyCobot320DataException, int)
            elif parameter == "gripper_finger_id":
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 1 or value > 5:
                    raise MyCobot320DataException("The range of 'gripper_id' in {} is 1 ~ 6, but the received value is {}".format(parameter, value))
            elif parameter == "clockwise":
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 0 or value > 16:
                    raise MyCobot320DataException("The range of 'value' in {} is 0 ~ 16, but the received value is {}".format(parameter, value))
            elif parameter in ["min_pressure", "gripper_i"]:
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 0 or value > 254:
                    raise MyCobot320DataException("The range of 'value' in {} is 0 ~ 254, but the received value is {}".format(parameter, value))
            elif parameter in ["gripper_p", "gripper_d"]:
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value < 0 or value > 254:
                    raise MyCobot320DataException("The range of 'value' in {} is 0 ~ 254, but the received value is {}".format(parameter, value))
            elif parameter == 'pinch_pose':
                check_0_or_1(parameter, value, [0, 1, 2, 3, 4], value_type, MyCobot320DataException, int)

            elif parameter == 'rank_mode':
                pinch_pose_val = kwargs.get("pinch_pose", None)
                if pinch_pose_val == 4:
                    valid_range = list(range(1, 21))  # [1 ~ 20]
                else:
                    valid_range = list(range(0, 6))  # [0 ~ 5]
                check_0_or_1(parameter, value, valid_range, value_type, MyCobot320DataException, int)

            elif parameter == 'idle_flag':
                check_0_or_1(parameter, value, [0, 1, 2, 3, 4], value_type, MyCobot320DataException, int)

            elif parameter == 'increment_angle':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1
                span = abs(robot_limit[class_name]["angles_max"][index] - robot_limit[class_name]["angles_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MyCobot320DataException("increment angle value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))

            elif parameter == 'increment_coord':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1  # Get the index based on the ID
                span = abs(robot_limit[class_name]["coords_max"][index] - robot_limit[class_name]["coords_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MyCobot320DataException(
                        "Coordinate increment value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))
            elif parameter in ["pin_no_basic_input", "pin_no_basic_output"]:
                check_value_type(parameter, value_type, MyCobot320DataException, int)
                if value not in [1, 2, 3, 4, 5, 6]:
                    raise MyCobot320DataException(
                        "The value supported by parameter {} is in [1, 2, 3, 4, 5, 6], but the received value is {}".format(
                            parameter, value))
            else:
                public_check(parameter_list, kwargs, robot_limit, class_name, MyCobot320DataException)
    elif class_name in ["MechArm"]:
        public_check(parameter_list, kwargs, robot_limit, class_name, MechArmDataException)
    elif class_name in ["MechArm270", "MechArmSocket"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter == 'id' and value not in robot_limit[class_name][parameter]:
                check_id(value, robot_limit[class_name][parameter], MechArmDataException)
            elif parameter == 'servo_data_id' and value not in [1, 2, 3, 4, 5, 6, 7]:
                raise MechArmDataException(
                    "The id not right, should be in {0}, but received {1}.".format([1, 2, 3, 4, 5, 6, 7], value))
            elif parameter == 'address_id' and value in range(0, 5):
                raise MechArmDataException(
                    "The address_id is invalid: should not be in [0, 1, 2, 3, 4], but received {}.".format(value))
            elif parameter == 'get_pin_no':
                check_0_or_1(parameter, value, [19, 22], value_type, MechArmDataException, int)
            elif parameter == 'set_pin_no':
                check_0_or_1(parameter, value, [23, 33], value_type, MechArmDataException, int)
            elif parameter == 'rgb':
                check_rgb_value(value, MechArmDataException, class_name)
            elif parameter == 'value':
                check_value_type(parameter, value_type, MechArmDataException, int)
                if value < 0 or value > 4096:
                    raise MechArmDataException(
                        "The range of {} is 0 ~ 4096, but the received value is {}".format(parameter, value))
            elif parameter == 'pin_mode':
                check_value_type(parameter, value_type, MechArmDataException, int)
                if value not in [0, 1, 2]:
                    raise MechArmDataException(
                        "The data supported by parameter {} is 0 or 1 or 2, but the received value is {}".format(
                            parameter,
                            value))
            elif parameter == 'pin_signal':
                check_0_or_1(parameter, value, [0, 1], value_type, MechArmDataException, int)
            elif parameter == 'speed':
                check_value_type(parameter, value_type, MechArmDataException, int)
                if not 1 <= value <= 100:
                    raise MechArmDataException(
                        "speed value not right, should be 1 ~ 100, the received speed is %s"
                        % value
                    )
            elif parameter == 'flag':
                if value is not None:
                    check_0_or_1(parameter, value, [0, 1, 254], value_type, MechArmDataException, int)
            elif parameter == 'pin_io_mode':
                check_0_or_1(parameter, value, [0, 1], value_type, MechArmDataException, int)
            elif parameter == 'gripper_type':
                if value is not None:
                    check_0_or_1(parameter, value, [1, 3, 4, 5], value_type, MechArmDataException, int)
            elif parameter == '_type_1':
                if value is not None:
                    check_0_or_1(parameter, value, [1, 2, 3, 4, 5], value_type, MechArmDataException, int)
                # if value not in [0, 1, 10]:
                #     raise exception_class("The data supported by parameter {} is 0 or 1 or 10, but the received value is {}".format(parameter, value))
            elif parameter == 'gripper_value':
                check_value_type(parameter, value_type, MechArmDataException, int)
                if value < 0 or value > 100:
                    raise MechArmDataException(
                        "The range of {} is 0 ~ 100, but the received value is {}".format(parameter, value))
            elif parameter in ['account', 'password']:
                check_value_type(parameter, value_type, MechArmDataException, str)
            elif parameter in ['rftype', 'move_type', 'end', 'is_linear', 'status', 'mode', 'direction', 'position_id']:
                check_0_or_1(parameter, value, [0, 1], value_type, MechArmDataException, int)
            elif parameter == 'acceleration':
                check_value_type(parameter, value_type, MechArmDataException, int)
                if not 1 <= value <= 100:
                    raise MechArmDataException(
                        "{} value not right, should be 1 ~ 100, the received is {}".format(parameter, value)
                    )
            if parameter == "angles":
                check_angles(value, robot_limit, class_name, MechArmDataException)
            elif parameter == 'angle':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1
                if value < robot_limit[class_name]["angles_min"][index] or value > \
                        robot_limit[class_name]["angles_max"][
                            index]:
                    raise MechArmDataException(
                        "angle value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index],
                            value
                        )
                    )
            elif parameter == "coords":
                check_coords(parameter, value, robot_limit, class_name, MechArmDataException)
            elif parameter == 'coord':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1  # Get the index based on the ID

                if value < robot_limit[class_name]["coords_min"][index] or value > \
                        robot_limit[class_name]["coords_max"][index]:
                    raise MechArmDataException(
                        "Coordinate value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["coords_min"][index],
                            robot_limit[class_name]["coords_max"][index],
                            value
                        )
                    )
            elif parameter == 'encoder':
                check_value_type(parameter, value_type, MechArmDataException, int)
                if not 0 <= value <= 4096:
                    raise MechArmDataException(f"The range of encoder is 0 ~ 4096, but the received value is {value}")
            elif parameter == 'encoders':
                if len(value) != 6:
                    raise MechArmDataException("The length of `encoders` must be 6.")
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MechArmDataException, int)
                    if data < 0 or data > 4096:
                        raise MechArmDataException(
                            "The range of encoder is 0 ~ 4096, but the received value is {}".format(data))
            elif parameter == 'speeds':
                if len(value) not in [6, 7]:
                    raise MechArmDataException(
                        "The length of `speeds` must be 6. but the received value is {}".format(value))
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MechArmDataException, int)
                    if data < 1 or data > 6000:
                        raise MechArmDataException(
                            "The range of speed is 1 ~ 6000, but the received value is {}".format(data))
            elif parameter in ['servo_id_pdi', 'get_encode_id']:
                check_value_type(parameter, value_type, MechArmDataException, int)
                if value < 1 or value > 7:
                    raise MechArmDataException("The range of id is 1 ~ 6 or 7, but the received is {}".format(value))
            elif parameter in ['set_encode_id']:
                check_value_type(parameter, value_type, MechArmDataException, int)
                if value < 1 or value > 6:
                    raise MechArmDataException("The range of id is 1 ~ 6, but the received is {}".format(value))
            elif parameter == "torque":
                torque_min = 150
                torque_max = 980
                if value < torque_min or value > torque_max:
                    raise MechArmDataException(
                        "The range of torque is {} ~ {}, but the received is {}".format(torque_min, torque_max, value))
            elif parameter == "current":
                current_min = 1
                current_max = 500
                if value < current_min or value > current_max:
                    raise MechArmDataException(
                        "The range of current is {} ~ {}, but the received is {}".format(current_min, current_max,
                                                                                         value))
            elif parameter == 'end_direction':
                check_0_or_1(parameter, value, [1, 2, 3], value_type, MechArmDataException, int)
            elif parameter == 'is_torque':
                if value is not None:
                    check_0_or_1(parameter, value, [0, 1], value_type, MechArmDataException, int)
            elif parameter in ["pin_no_basic_input", "pin_no_basic_io_mode"]:
                check_value_type(parameter, value_type, MechArmDataException, int)
                if value not in [2, 5, 21, 22, 26, 35, 36]:
                    raise MechArmDataException(
                        "The value supported by parameter {} is in [2, 5, 21, 22, 26, 35, 36], but the received value is {}".format(
                            parameter, value))
            elif parameter == "pin_no_basic_output":
                check_value_type(parameter, value_type, MechArmDataException, int)
                if value not in [2, 5, 21, 22, 26]:
                    raise MechArmDataException(
                        "The value supported by parameter {} is in [2, 5, 21, 22, 26], but the received value is {}".format(
                            parameter, value))
            elif parameter == "set_pin_no_basic_io_mode":
                check_value_type(parameter, value_type, MechArmDataException, int)
                pin_io_mode = kwargs.get('pin_io_mode', None)
                if pin_io_mode == 1:
                    pin_no = [2, 5, 21, 22, 26]
                else:
                    pin_no = [2, 5, 21, 22, 26, 35, 36]
                if value not in pin_no:
                    raise MechArmDataException(
                        "The value supported by parameter {} is in {}, but the received value is {}".format(
                            parameter, pin_no, value))
            elif parameter == "i2c_addr":
                check_value_type(parameter, value_type, MechArmDataException, int)
                if not 0x00 <= value <= 0x7D:
                    raise MechArmDataException(
                        "The value supported by parameter {} is in 0x00 ~ 0x7D, but the received value is {}".format(
                            parameter, value))
            elif parameter == "i2c_reg":
                check_value_type(parameter, value_type, MechArmDataException, int)
                if not 0x0000 <= value <= 0xFFFF:
                    raise MechArmDataException(
                        "The value supported by parameter {} is in 0x0000 ~ 0xFFFF, but the received value is {}".format(
                            parameter, value))
            elif parameter == "i2c_len":
                check_value_type(parameter, value_type, MechArmDataException, int)
                if not 1 <= value <= MAX_BASIC_I2C_DATA_LEN:
                    raise MechArmDataException(
                        "The value supported by parameter {} is in 1 ~ {}, but the received value is {}".format(
                            parameter, MAX_BASIC_I2C_DATA_LEN, value))
            elif parameter == "i2c_data":
                check_value_type(parameter, value_type, MechArmDataException, list)
                if not 1 <= len(value) <= MAX_BASIC_I2C_DATA_LEN:
                    raise MechArmDataException(
                        "The length of parameter {} should be 1 ~ {}, but the received length is {}".format(
                            parameter, MAX_BASIC_I2C_DATA_LEN, len(value)))
                for data_byte in value:
                    if not isinstance(data_byte, int) or not 0 <= data_byte <= 255:
                        raise MechArmDataException(
                            "The value supported by parameter {} is in 0 ~ 255, but the received value is {}".format(
                                parameter, data_byte))
            else:
                public_check(parameter_list, kwargs, robot_limit, class_name, MechArmDataException)
    elif class_name in ["MyArm", "MyArmSocket"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter == 'id' and value not in robot_limit[class_name][parameter]:
                check_id(value, robot_limit[class_name][parameter], MyArmDataException)
            elif parameter == 'rgb':
                check_rgb_value(value, MyArmDataException, class_name)
            elif parameter == 'address_id' and value in range(0, 5):
                raise MyArmDataException(
                    "The address_id is invalid: should not be in [0, 1, 2, 3, 4], but received {}.".format(value))
            elif parameter == 'value':
                check_value_type(parameter, value_type, MyArmDataException, int)
                if value < 0 or value > 4096:
                    raise MyArmDataException(
                        "The range of {} is 0 ~ 4096, but the received value is {}".format(parameter, value))
            elif parameter == 'pin_mode':
                check_value_type(parameter, value_type, MyArmDataException, int)
                if value not in [0, 1, 2]:
                    raise MyArmDataException(
                        "The data supported by parameter {} is 0 or 1 or 2, but the received value is {}".format(
                            parameter,
                            value))
            elif parameter == 'pin_signal':
                check_0_or_1(parameter, value, [0, 1], value_type, MyArmDataException, int)
            elif parameter == 'speed':
                check_value_type(parameter, value_type, MyArmDataException, int)
                if not 1 <= value <= 100:
                    raise MyArmDataException(
                        "speed value not right, should be 1 ~ 100, the received speed is %s"
                        % value
                    )
            elif parameter == 'flag':
                check_0_or_1(parameter, value, [0, 1, 254], value_type, MyArmDataException, int)
            elif parameter == 'gripper_type':
                check_0_or_1(parameter, value, [1, 3, 4], value_type, MyArmDataException, int)
            elif parameter == '_type_1':
                check_0_or_1(parameter, value, [1, 2, 3, 4], value_type, MyArmDataException, int)
                # if value not in [0, 1, 10]:
                #     raise exception_class("The data supported by parameter {} is 0 or 1 or 10, but the received value is {}".format(parameter, value))
            elif parameter == 'gripper_value':
                check_value_type(parameter, value_type, MyArmDataException, int)
                if value < 0 or value > 100:
                    raise MyArmDataException(
                        "The range of {} is 0 ~ 100, but the received value is {}".format(parameter, value))
            elif parameter in ['account', 'password']:
                check_value_type(parameter, value_type, MyArmDataException, str)
            elif parameter == 'coords':
                check_coords(parameter, value, robot_limit, class_name, MyArmDataException)
            elif parameter in ['rftype', 'move_type', 'end', 'is_linear', 'status', 'mode', 'direction']:
                check_0_or_1(parameter, value, [0, 1], value_type, MyArmDataException, int)
            elif parameter == 'acceleration':
                check_value_type(parameter, value_type, MyArmDataException, int)
                if not 1 <= value <= 100:
                    raise MyArmDataException(
                        "{} value not right, should be 1 ~ 100, the received is {}".format(parameter, value)
                    )
            elif parameter == "angles":
                if not isinstance(value, list):
                    raise MyArmDataException("`angles` must be a list.")
                # Check angles
                if len(value) != 7:
                    raise MyArmDataException("The length of `angles` must be 7.")
                for idx, angle in enumerate(value):
                    if not robot_limit[class_name]["angles_min"][idx] <= angle <= robot_limit[class_name]["angles_max"][
                        idx]:
                        raise MyArmDataException(
                            "Has invalid angle value, error on index {0}. Received {3} but angle should be {1} ~ {2}.".format(
                                idx, robot_limit[class_name]["angles_min"][idx],
                                robot_limit[class_name]["angles_max"][idx], angle
                            )
                        )
            elif parameter == 'angle':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1
                if value < robot_limit[class_name]["angles_min"][index] or value > \
                        robot_limit[class_name]["angles_max"][
                            index]:
                    raise MyArmDataException(
                        "angle value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index],
                            value
                        )
                    )
            elif parameter == 'coord':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1  # Get the index based on the ID

                if value < robot_limit[class_name]["coords_min"][index] or value > \
                        robot_limit[class_name]["coords_max"][index]:
                    raise MechArmDataException(
                        "Coordinate value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["coords_min"][index],
                            robot_limit[class_name]["coords_max"][index],
                            value
                        )
                    )
            elif parameter == 'encoders':
                if len(value) != 7:
                    raise MyArmDataException("The length of `encoders` must be 7.")
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyArmDataException, int)
                    if data < 0 or data > 4096:
                        raise MyArmDataException(
                            "The range of encoder is 0 ~ 4096, but the received value is {}".format(data))
            elif parameter == 'speeds':
                if len(value) != 7:
                    raise MyArmDataException("The length of `speeds` must be 7.")
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyArmDataException, int)
                    if data < 1 or data > 6000:
                        raise MyArmDataException(
                            "The range of speed is 1 ~ 6000, but the received value is {}".format(data))
            elif parameter in ['servo_id_pdi', 'get_encode_id']:
                check_value_type(parameter, value_type, MyArmDataException, int)
                if value < 1 or value > 8:
                    raise MyArmDataException("The range of id is 1 ~ 7 or 8, but the received is {}".format(value))
            elif parameter in ['set_encode_id']:
                check_value_type(parameter, value_type, MyArmDataException, int)
                if value < 1 or value > 7:
                    raise MyArmDataException("The range of id is 1 ~ 7, but the received is {}".format(value))
            elif parameter == "torque":
                torque_min = 150
                torque_max = 980
                if value < torque_min or value > torque_max:
                    raise MyArmDataException(
                        "The range of torque is {} ~ {}, but the received is {}".format(torque_min, torque_max, value))
            elif parameter == "current":
                current_min = 1
                current_max = 500
                if value < current_min or value > current_max:
                    raise MyArmDataException(
                        "The range of current is {} ~ {}, but the received is {}".format(current_min, current_max,
                                                                                         value))
            elif parameter == 'end_direction':
                check_0_or_1(parameter, value, [1, 2, 3], value_type, MyArmDataException, int)
    elif class_name in ["MyPalletizer260", "MyPalletizerSocket"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter == 'id' and value not in robot_limit[class_name][parameter]:
                check_id(value, robot_limit[class_name][parameter], MyPalletizer260DataException)
            elif parameter == 'servo_data_id' and value not in [1, 2, 3, 4, 7]:
                raise MyPalletizer260DataException(
                    "The id not right, should be in {0}, but received {1}.".format([1, 2, 3, 4, 7], value))
            elif parameter == 'address_id' and value in range(0, 5):
                raise MyCobot280DataException(
                    "The address_id is invalid: should not be in [0, 1, 2, 3, 4], but received {}.".format(value))
            elif parameter == 'get_pin_no':
                check_0_or_1(parameter, value, [19, 22], value_type, MyPalletizer260DataException, int)
            elif parameter == 'set_pin_no':
                check_0_or_1(parameter, value, [23, 33], value_type, MyPalletizer260DataException, int)
            elif parameter == 'rgb':
                check_rgb_value(value, MyPalletizer260DataException, class_name)
            elif parameter == 'value':
                check_value_type(parameter, value_type, MyPalletizer260DataException, int)
                if value < 0 or value > 4096:
                    raise MyPalletizer260DataException(
                        "The range of {} is 0 ~ 4096, but the received value is {}".format(parameter, value))
            elif parameter == 'pin_mode':
                check_value_type(parameter, value_type, MyPalletizer260DataException, int)
                if value not in [0, 1, 2]:
                    raise MyPalletizer260DataException(
                        "The data supported by parameter {} is 0 or 1 or 2, but the received value is {}".format(
                            parameter,
                            value))
            elif parameter == 'pin_signal':
                check_0_or_1(parameter, value, [0, 1], value_type, MyPalletizer260DataException, int)
            elif parameter == 'speed':
                check_value_type(parameter, value_type, MyPalletizer260DataException, int)
                if not 1 <= value <= 100:
                    raise MyPalletizer260DataException(
                        "speed value not right, should be 1 ~ 100, the received speed is %s"
                        % value
                    )
            elif parameter == 'flag':
                check_0_or_1(parameter, value, [0, 1, 254], value_type, MyPalletizer260DataException, int)
            elif parameter == 'gripper_type':
                check_0_or_1(parameter, value, [1, 3, 4], value_type, MyPalletizer260DataException, int)
            elif parameter == '_type_1':
                check_0_or_1(parameter, value, [1, 2, 3, 4, 5], value_type, MyPalletizer260DataException, int)
                # if value not in [0, 1, 10]:
                #     raise exception_class("The data supported by parameter {} is 0 or 1 or 10, but the received value is {}".format(parameter, value))
            elif parameter == 'gripper_value':
                check_value_type(parameter, value_type, MyPalletizer260DataException, int)
                if value < 0 or value > 100:
                    raise MyPalletizer260DataException(
                        "The range of {} is 0 ~ 100, but the received value is {}".format(parameter, value))
            elif parameter in ['account', 'password']:
                check_value_type(parameter, value_type, MyPalletizer260DataException, str)
            elif parameter in ['rftype', 'move_type', 'end', 'is_linear', 'status', 'mode', 'direction', 'position_id']:
                check_0_or_1(parameter, value, [0, 1], value_type, MyPalletizer260DataException, int)
            elif parameter == 'acceleration':
                check_value_type(parameter, value_type, MyPalletizer260DataException, int)
                if not 1 <= value <= 100:
                    raise MyPalletizer260DataException(
                        "{} value not right, should be 1 ~ 100, the received is {}".format(parameter, value)
                    )
            elif parameter == "angles":
                if not isinstance(value, list):
                    raise MyPalletizer260DataException("`angles` must be a list.")
                # Check angles
                if len(value) != 4:
                    raise MyPalletizer260DataException("The length of `angles` must be 4.")
                for idx, angle in enumerate(value):
                    if not robot_limit[class_name]["angles_min"][idx] <= angle <= robot_limit[class_name]["angles_max"][
                        idx]:
                        raise MyPalletizer260DataException(
                            "Has invalid angle value, error on index {0}. Received {3} but angle should be {1} ~ {2}.".format(
                                idx, robot_limit[class_name]["angles_min"][idx],
                                robot_limit[class_name]["angles_max"][idx], angle
                            )
                        )
            elif parameter == 'angle':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1
                if value < robot_limit[class_name]["angles_min"][index] or value > \
                        robot_limit[class_name]["angles_max"][
                            index]:
                    raise MyPalletizer260DataException(
                        "angle value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index],
                            value
                        )
                    )
            elif parameter == "coords":
                if not isinstance(value, list):
                    raise MyPalletizer260DataException("`coords` must be a list.")
                if len(value) != 4:
                    raise MyPalletizer260DataException("The length of `coords` must be 4.")
                for idx, coord in enumerate(value):
                    if not robot_limit[class_name]["coords_min"][idx] <= coord <= robot_limit[class_name]["coords_max"][
                        idx]:
                        raise MyPalletizer260DataException(
                            "Has invalid coord value, error on index {0}. received {3} .but angle should be {1} ~ {2}.".format(
                                idx, robot_limit[class_name]["coords_min"][idx],
                                robot_limit[class_name]["coords_max"][idx], coord
                            )
                        )
            elif parameter == 'coord':
                id = kwargs.get('id', None)
                index = robot_limit[class_name]['id'][id - 1] - 1  # Get the index based on the ID

                if value < robot_limit[class_name]["coords_min"][index] or value > \
                        robot_limit[class_name]["coords_max"][index]:
                    raise MechArmDataException(
                        "Coordinate value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["coords_min"][index],
                            robot_limit[class_name]["coords_max"][index],
                            value
                        )
                    )
            elif parameter == 'encoders':
                if len(value) != 4:
                    raise MyPalletizer260DataException("The length of `encoders` must be 4.")
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyPalletizer260DataException, int)
                    if data < 0 or data > 4096:
                        raise MyPalletizer260DataException(
                            "The range of encoder is 0 ~ 4096, but the received value is {}".format(data))
            elif parameter == 'speeds':
                if len(value) != 4:
                    raise MyPalletizer260DataException("The length of `speeds` must be 4.")
                for data in value:
                    data_type = type(data)
                    check_value_type(parameter, data_type, MyPalletizer260DataException, int)
                    if data < 1 or data > 6000:
                        raise MyPalletizer260DataException(
                            "The range of speed is 1 ~ 6000, but the received value is {}".format(data))
            elif parameter in ['servo_id_pdi', 'encode_id']:
                check_value_type(parameter, value_type, MyPalletizer260DataException, int)
                if value < 1 or (value > 4 and value != 7):
                    raise MyPalletizer260DataException(
                        "The range of id is 1 ~ 4 or 7, but the received is {}".format(value))
            elif parameter == "torque":
                torque_min = 150
                torque_max = 980
                if value < torque_min or value > torque_max:
                    raise MyPalletizer260DataException(
                        "The range of torque is {} ~ {}, but the received is {}".format(torque_min, torque_max, value))
            elif parameter == "current":
                current_min = 1
                current_max = 500
                if value < current_min or value > current_max:
                    raise MyPalletizer260DataException(
                        "The range of current is {} ~ {}, but the received is {}".format(current_min, current_max,
                                                                                         value))
            elif parameter == 'end_direction':
                check_0_or_1(parameter, value, [1, 2, 3], value_type, MyPalletizer260DataException, int)
            elif parameter in ["pin_no_basic_input", "pin_no_basic_output"]:
                check_value_type(parameter, value_type, MyPalletizer260DataException, int)
                if value not in [2, 5, 35, 36]:
                    raise MyPalletizer260DataException(
                        "The value supported by parameter {} is in [2, 5, 35, 36], but the received value is {}".format(
                            parameter, value))
            else:
                public_check(parameter_list, kwargs, robot_limit, class_name, MyPalletizer260DataException)
    elif class_name in ["MyArmM", "MyArmC", "MyArmMControl"]:
        if class_name == "MyArmM":
            Error = MyArmMDataException
        elif class_name == "MyArmC":
            Error = MyArmCDataException
        elif class_name == "MyArmMControl":
            Error = MyArmMControlException
        else:
            Error = ValueError

        class_name = kwargs.pop("class_name", None)
        limit_info = robot_limit[class_name]
        for parameter in parameter_list[1:]:
            value = kwargs[parameter]
            value_type = type(value)
            if parameter in ("servo_id", "joint_id", "coord_id") and value not in limit_info[parameter]:
                raise Error(f"The {parameter} not right, should be in {limit_info[parameter]}, but received {value}.")
            elif parameter == 'angle':
                i = kwargs['joint_id'] - 1
                min_angle = limit_info["angles_min"][i]
                max_angle = limit_info["angles_max"][i]
                if value < min_angle or value > max_angle:
                    raise Error(f"angle value not right, should be {min_angle} ~ {max_angle}, but received {value}")
            elif parameter == 'angles':
                if not value:
                    raise Error("angles value can't be empty")

                joint_length = len(limit_info["joint_id"])
                if len(value) != joint_length:
                    raise Error(f"The length of `angles` must be {joint_length}.")

                for i, v in enumerate(value):
                    min_angle = limit_info["angles_min"][i]
                    max_angle = limit_info["angles_max"][i]
                    if v < min_angle or v > max_angle:
                        raise Error(f"angle value not right, should be {min_angle} ~ {max_angle}, but received {v}")
            elif parameter == 'coord':
                coord_index = kwargs['coord_id'] - 1
                min_coord = limit_info["coord_min"][coord_index]
                max_coord = limit_info["coord_max"][coord_index]
                if not min_coord <= value <= max_coord:
                    raise Error(f"coord value not right, should be {min_coord} ~ {max_coord}, but received {value}")
            elif parameter == 'coords':
                if len(value) != 6:
                    raise Error("The length of `coords` must be 6.")

                for i, v in enumerate(value):
                    min_coord = limit_info["coord_min"][i]
                    max_coord = limit_info["coord_max"][i]
                    if not min_coord <= v <= max_coord:
                        raise Error(f"coord value not right, should be {min_coord} ~ {max_coord}, but received {v}")
            elif parameter == 'encoder':
                i = kwargs['servo_id'] - 1
                max_encoder = limit_info["encoders_max"][i]
                min_encoder = limit_info["encoders_min"][i]
                if value < min_encoder or value > max_encoder:
                    raise Error(f"angle value not right, should be {min_encoder} ~ {max_encoder}, but received {value}")
            elif parameter == 'encoders':
                if len(value) != 8:
                    raise Error("The length of `encoders` must be 8.")

                for i, v in enumerate(value):
                    max_encoder = limit_info["encoders_max"][i]
                    min_encoder = limit_info["encoders_min"][i]
                    if v < min_encoder or v > max_encoder:
                        raise Error(f"encoder value not right, should be {min_encoder} ~ {max_encoder}, but received {v}")

                if (2048 - value[1]) + (2048 - value[2]) != 0:
                    raise Error("The 2 and 3 servo encoder values must be reversed")

            elif parameter == "speed":
                check_value_type(parameter, value_type, TypeError, int)
                if not 1 <= value <= 100:
                    raise Error(f"speed value not right, should be 1 ~ 100, the received speed is {value}")
            elif parameter == "speeds":
                assert len(value) == 8, "The length of `speeds` must be 8."
                for i, s in enumerate(value):
                    if not 1 <= s <= 100:
                        raise Error(f"speed value not right, should be 1 ~ 100, the received speed is {value}")
            elif parameter == "servo_addr":
                if not isinstance(value, int):
                    raise Error(f"The {parameter} must be an integer.")

                if value in (0, 1, 2, 3, 4):
                    if class_name == "MyArmMControl":
                        raise Error("modification is not allowed between 0~4, current data id: {}".format(value))
                    raise Error("addr 0-4 cannot be modified")
            elif parameter == "account":
                pass

            elif parameter == "password":
                if not re.match(r'^[A-Za-z0-9]{8,63}$', value):
                    raise Error("The password must be 8-63 characters long and contain only letters and numbers.")
            elif parameter == "pin_number":
                pin = 6
                if class_name == "MyArmC":
                    pin = 2
                if not 1 <= value <= pin:
                    raise Error(f"The pin number must be between 1 and {pin}.")

            elif parameter in ("direction", "mode", "pin_signal", "is_linear", "move_type", "rftype", "status"):
                if not isinstance(value, int):
                    raise TypeError(f"The {parameter} must be an integer.")
                if value not in (0, 1):
                    raise Error(f"The {parameter} must be 0 or 1.")
            elif parameter == "end_direction":
                if value not in (1, 2, 3):
                    raise Error(f"end_direction not right, should be 1 ~ 3, the received end_direction is {value}")
            elif parameter == "gripper_flag":
                if value not in (0, 1, 254):
                    raise Error(f"gripper_flag not right, should be in (0, 1, 254), the received gripper_flag is {value}")
            elif parameter == "gripper_value":
                if not 0 <= value <= 100:
                    raise Error(f"gripper_value not right, should be 0 ~ 100, the received gripper_value is {value}")
            elif parameter == "basic_pin_number":
                if not isinstance(value, int):
                    raise Error(f"The {parameter} must be an integer.")

                if not 1 <= value <= 6:
                    raise Error("The basic pin number must be between 1 ~ 6.")
            elif parameter == "rgb":
                for v in value:
                    if not 0 <= v <= 255:
                        raise Error(f"rgb value not right, should be 0 ~ 255, the received rgb is {value}")

            elif parameter in ("P", "I", "D") and not 0 <= value <= 254:
                raise Error("data must be between 0 and 254")

            elif parameter in ("cw", "cww"):
                servo_id = kwargs['servo_id']
                max_data = 16 if servo_id == 8 else 32

                if not 0 <= value <= max_data:
                    raise Error(f"data must be between 0 and {max_data}")

            elif parameter == "servo_mode" and value not in (1, 2):
                raise Error('mode must be 1 or 2')

            elif parameter == "servo_data" and value not in range(0, 4097):
                raise Error('data must be between 0 and 4096')

            elif parameter == "maximum_queue_length" and not 0 < value <= 100:
                raise Error("max_len must be between 0 and 100")

            elif parameter == "tool_pin_number" and value not in (1, 2):
                raise Error("pin must be 1 or 2")

            elif parameter == "color" and not all(0 <= v <= 255 for v in value):
                raise Error(f"rgb value not right, should be 0 ~ 255, the received rgb is {value}")

            elif parameter == "drag_speeds":

                if len(kwargs['encoders']) != len(value):
                    raise Error("encoders and speeds must have the same length")

                for sid, speed in enumerate(value):
                    if -10000 < speed < 1000:
                        continue

                    raise MyArmMDataException(f"servo {sid} speed must be between -10000 and 1000")

            elif parameter == "assist_io_number" and value not in range(1, 7):
                raise Error(f"io number value not right, should be 1 ~ 6, the received value is {value}")

            elif parameter == "tool_btn_click_mode":
                if not isinstance(value, int):
                    raise Error(f"mode not right, should be in {value}")

                if value not in (1, 2, 3, 254):
                    raise Error('mode must be 1, 2, 3 or 254')

    elif class_name in ["Pro630", "Pro630Client"]:
        limit_info = robot_limit[class_name]
        for parameter, value in kwargs.items():
            value_type = type(value)
            if parameter in ("servo_id", "joint_id", "coord_id") and value not in limit_info[parameter]:
                raise ValueError(
                    f"The {parameter} not right, should be in {limit_info[parameter]}, but received {value}.")
            elif parameter == 'angle':
                i = kwargs['joint_id'] - 1
                min_angle = limit_info["angles_min"][i]
                max_angle = limit_info["angles_max"][i]
                if value < min_angle or value > max_angle:
                    raise ValueError(
                        f"angle value not right, should be {min_angle} ~ {max_angle}, but received {value}")
            elif parameter == 'angles':
                if not value:
                    raise ValueError("angles value can't be empty")

                joint_length = len(limit_info["joint_id"])
                if len(value) != joint_length:
                    raise ValueError(f"The length of `angles` must be {joint_length}.")

                for i, v in enumerate(value):
                    min_angle = limit_info["angles_min"][i]
                    max_angle = limit_info["angles_max"][i]
                    if v < min_angle or v > max_angle:
                        raise ValueError(
                            f"angle value not right, should be {min_angle} ~ {max_angle}, but received {v}")
            elif parameter == 'coord':
                coord_index = kwargs['coord_id'] - 1
                min_coord = limit_info["coords_min"][coord_index]
                max_coord = limit_info["coords_max"][coord_index]
                if not min_coord <= value <= max_coord:
                    raise ValueError(
                        f"coord value not right, should be {min_coord} ~ {max_coord}, but received {value}")
            elif parameter == 'coords':
                if len(value) != 6:
                    raise ValueError("The length of `coords` must be 6.")

                for i, v in enumerate(value):
                    min_coord = limit_info["coords_min"][i]
                    max_coord = limit_info["coords_max"][i]
                    if not min_coord <= v <= max_coord:
                        raise ValueError(
                            f"coord value not right, should be {min_coord} ~ {max_coord}, but received {v}")
            elif parameter == "speed":
                check_value_type(parameter, value_type, TypeError, int)
                if not 1 <= value <= 100:
                    raise ValueError(f"speed value not right, should be 1 ~ 100, the received speed is {value}")
            elif parameter == "speeds":
                assert len(value) == 8, "The length of `speeds` must be 8."
                for i, s in enumerate(value):
                    if not 1 <= s <= 100:
                        raise ValueError(
                            f"speed value not right, should be 1 ~ 100, the received speed is {value}")
    elif class_name in ("MyCobot280RDK-X5", ):
        robotic_limit_table = RobotLimit.robot_limit["MyCobot280RDK-X5"]
        kwargs.pop("class_name", None)
        for parameter, value in kwargs.items():
            if value is None:
                continue

            if parameter in ("servo_id", "joint_id", "coord_id"):
                servo_ids = robot_limit[class_name][parameter]
                if value not in servo_ids:
                    raise ValueError(f"The {parameter} not right, should be in {servo_ids}, but received {value}.")

            elif parameter in ('angle', 'coord'):
                if parameter == "angle":
                    _id = kwargs.get("joint_id")
                else:
                    _id = kwargs.get("coord_id")

                index = _id - 1
                minimum_position = robotic_limit_table[f"{parameter}s_min"][index]
                maximum_position = robotic_limit_table[f"{parameter}s_max"][index]
                if not minimum_position <= value <= maximum_position:
                    raise ValueError(
                        f"The {parameter} not right, should be in {minimum_position} ~ {maximum_position}, but received {value}."
                    )

            elif parameter in ('angles', 'coords'):
                if len(value) != 6:
                    raise ValueError(f"The length of `{parameter}` must be 6.")
                minimum_position = robotic_limit_table[f"{parameter}_min"]
                maximum_position = robotic_limit_table[f"{parameter}_max"]
                for index, angle in enumerate(value):
                    min_pos = minimum_position[index]
                    max_pos = maximum_position[index]
                    if not min_pos <= angle <= max_pos:
                        raise ValueError(
                            f"The {parameter} not right, should be in {min_pos} ~ {max_pos}, but received {angle}."
                        )

            elif parameter == "speed":
                if not 1 <= value <= 100:
                    raise ValueError(f"speed value not right, should be 1 ~ 100, the received speed is {value}")

            elif parameter == "speeds":
                if len(value) != 6:
                    raise ValueError("The length of `speeds` must be 6.")

                for speed in value:
                    if not 1 <= speed <= 100:
                        raise ValueError(f"speed value not right, should be 1 ~ 100, the received speed is {speed}")

            elif parameter == 'encoder':
                if not 0 <= value <= 4096:
                    raise ValueError(f"The range of encoder is 0 ~ 4096, but the received value is {value}")

            elif parameter == 'encoders':
                if not len(value) == 6:
                    raise ValueError(f"The length of encoders is 6, but the received value is {len(value)}")

                for encoder in value:
                    if not 0 <= encoder <= 4096:
                        raise ValueError(f"The range of encoder is 0 ~ 4096, but the received value is {encoder}")
            elif parameter == "drag_speeds":
                if len(value) != 6:
                    raise ValueError("The length of `speeds` must be 6.")

                for speed in value:
                    if not 1 <= speed <= 10000:
                        raise ValueError(f"speed value not right, should be 1 ~ 10000, the received speed is {speed}")

            elif parameter in (
                "monitor_state", "fresh_mode", "vision_mode", "move_type", "pin_signal", "transponder_mode",
                "reference_frame_type", "end_type", "direction", "coord_mode"
            ):
                if value not in (0, 1):
                    raise ValueError(f"The {parameter} not right, should be in (0, 1), but received {value}.")

            elif parameter == "gripper_state":
                if value not in (0, 1, 254):
                    raise ValueError(f"The {parameter} not right, should be in (0, 1, 254), but received {value}.")

            elif parameter == "gripper_speed":
                if not 0 <= value <= 100:
                    raise ValueError(f"The gripper_speed value not right, should be 0 ~ 100, the received speed is {value}")
            elif parameter == "gripper_torque":
                if not 150 <= value <= 980:
                    raise ValueError(f"The gripper_torque value not right, should be 150 ~ 980, the received speed is {value}")
            elif parameter == "gripper_type":
                gripper_types = (1, 2, 3, 4)
                if value not in gripper_types:
                    raise ValueError(f"The gripper_type not right, should be in {gripper_types}, but received {value}.")
            elif parameter == "is_torque":
                torque_gripper_types = (0, 1)
                if value not in torque_gripper_types:
                    raise ValueError(f"The is_torque not right, should be in {torque_gripper_types}, but received {value}.")
            elif parameter == "value":
                if not 0 <= value <= 4096:
                    raise ValueError(f"The value not right, should be 0 ~ 4096, but received {value}.")
            elif parameter == "protect_current":
                if not 1 <= value <= 500:
                    raise ValueError(f"The protect_current not right, should be 1 ~ 500, but received {value}.")
            elif parameter == "end_direction":
                if value not in (1, 2, 3):
                    raise ValueError(f"The end_direction not right, should be in (1, 2, 3), but received {value}.")

            elif parameter == "color":
                for color in value:
                    if not 0 <= color <= 255:
                        raise ValueError(f"The color not right, should be 0 ~ 255, but received {color}.")
    elif class_name in ["Pro450Client", "Pro450ClientNew"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter == "pin_no_base":
                check_0_or_1(parameter, value, [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12], value_type, MyCobotPro450DataException, int)
            elif parameter in ["pin_no", "communicate_mode"]:
                check_0_or_1(parameter, value, [1, 2], value_type, MyCobotPro450DataException, int)
            elif parameter in ['pin_signal', 'value', 'state', 'direction', 'vr_mode', 'rftype', 'end', 'is_linear', 'mode', 'deceleration',
                               'communication_mode', 'protocol_mode', 'state', 'damping']:
                check_0_or_1(parameter, value, [0, 1], value_type, MyCobotPro450DataException, int)
            elif parameter == "move_type":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value not in [0, 1, 2, 3, 4]:
                    raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 4, but received {}".format(parameter, value))
            elif parameter == "machine_version":
                check_0_or_1(parameter, value, [1, 2], value_type, MyCobotPro450DataException, int)
            elif parameter in ['log_state']:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 255:
                    raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 255, but received {}".format(parameter, value))
            elif parameter in ['max_acc']:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                mode = kwargs.get('mode', None)
                if mode == 0:
                    if not (1 <= value <= 200):
                        raise MyCobotPro450DataException(
                            f"The parameter {parameter} only supports 1 ~ 200 (angle mode), but received {value}")
                elif mode == 1:
                    if not (1 <= value <= 400):
                        raise MyCobotPro450DataException(
                            f"The parameter {parameter} only supports 1 ~ 400 (coord mode), but received {value}")
            elif parameter in ['max_speed']:
                mode = kwargs.get('mode', None)
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if mode == 0:
                    if not (1 <= value <= 150):
                        raise MyCobotPro450DataException(
                            f"The parameter {parameter} only supports 1 ~ 150 (angle mode), but received {value}")
                elif mode == 1:
                    if not (1 <= value <= 200):
                        raise MyCobotPro450DataException(
                            f"The parameter {parameter} only supports 1 ~ 200 (coord mode), but received {value}")
            elif parameter in['joint_id', 'coord_id']:
                if value not in robot_limit[class_name][parameter]:
                    check_id(value, robot_limit[class_name][parameter], MyCobotPro450DataException)
            elif parameter in ["servo_restore", "set_motor_enabled"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value not in [1, 2, 3, 4, 5, 6, 254]:
                    raise MyCobotPro450DataException(
                        "The joint_id should be in [1,2,3,4,5,6,254], but received {}".format(value))
            elif parameter in ['angle', 'degree']:
                joint_id = kwargs.get('joint_id', None)
                index = robot_limit[class_name]['joint_id'][joint_id - 1] - 1
                if value < robot_limit[class_name]["angles_min"][index] or value > robot_limit[class_name]["angles_max"][index]:
                    raise MyCobotPro450DataException(
                        "angle value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["angles_min"][index], robot_limit[class_name]["angles_max"][index], value))
            elif parameter == 'coord':
                coord_id = kwargs.get('coord_id', None)
                index = robot_limit[class_name]['coord_id'][coord_id - 1] - 1  # Get the index based on the ID

                if value < robot_limit[class_name]["coords_min"][index] or value > robot_limit[class_name]["coords_max"][index]:
                    raise MyCobotPro450DataException(
                        "Coordinate value not right, should be {0} ~ {1}, but received {2}".format(
                            robot_limit[class_name]["coords_min"][index],robot_limit[class_name]["coords_max"][index], value))
            elif parameter == 'speed':
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if not 1 <= value <= 100:
                    raise MyCobotPro450DataException(
                        "speed value not right, should be 1 ~ 100, the error speed is {}".format(value))
            elif parameter == "angles":
                check_angles(value, robot_limit, class_name, MyCobotPro450DataException)
            elif parameter == 'coords':
                check_coords(parameter, value, robot_limit, class_name, MyCobotPro450DataException)
            elif parameter == "rank_mode":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 4:
                    raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 4, but received {}".format(parameter, value))
                rank_mode_value = kwargs.get('rank_mode_value', None)
                if value == 0 and rank_mode_value is not None:
                    raise MyCobotPro450DataException(
                        "The parameter {} restores default parameters and does not require 'value', but received {}".format(parameter, rank_mode_value))
            elif parameter == "get_rank_mode":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 1 or value > 4:
                    raise MyCobotPro450DataException("The parameter {} only supports 1 ~ 4, but received {}".format(parameter, value))
            elif parameter == "rank_mode_value":
                rank_mode = kwargs.get('rank_mode', None)
                if rank_mode == 0:
                    return
                if value is None:
                    raise MyCobotPro450DataException("value is required when rank_mode is not 0")
                else:
                    check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                    if value < 0 or value > 10000:
                        raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 10000, but received {}".format(parameter, value))
            elif parameter == 'rank':
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 1 or value > 5:
                    raise MyCobotPro450DataException("The parameter {} only supports 1 ~ 5, but received {}".format(parameter, value))
            elif parameter == 'rank_value':
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if not 1 <= value <= 255:
                    raise MyCobotPro450DataException(
                        "rank value not right, should be 1 ~ 255, the error speed is {}".format(value))
            elif parameter == "axis":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value not in [1,2,3]:
                    raise MyCobotPro450DataException("The parameter {} only supports 1, 2, 3, but received {}".format(parameter, value))
            elif parameter == 'increment_angle':
                joint_id = kwargs.get('joint_id', None)
                index = robot_limit[class_name]['joint_id'][joint_id - 1] - 1
                span = abs(robot_limit[class_name]["angles_max"][index] - robot_limit[class_name]["angles_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MyCobotPro450DataException("increment angle value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))

            elif parameter == 'increment_coord':
                coord_id = kwargs.get('coord_id', None)
                index = robot_limit[class_name]['coord_id'][coord_id - 1] - 1  # Get the index based on the ID
                span = abs(robot_limit[class_name]["coords_max"][index] - robot_limit[class_name]["coords_min"][index])

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise MyCobotPro450DataException(
                        "Coordinate increment value not right, should be {0} ~ {1}, but received {2}".format(increment_min, increment_max,value))
            elif parameter == "threshold_value":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 50 or value > 250:
                    raise MyCobotPro450DataException("The parameter {} only supports 50 ~ 250, but received {}".format(parameter, value))
            elif parameter == "comp_value":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 50:
                    raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 50, but received {}".format(parameter, value))
            elif parameter == "trajectory":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value not in [0,1]:
                    raise MyCobotPro450DataException("The parameter {} only supports [0,1], but received {}".format(parameter, value))
            elif parameter == 'add':
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 62:
                    raise MyCobotPro450DataException(
                        "The parameter {} only supports 0 ~ 62, but received {}".format(parameter, value))
            elif parameter == 'rgb':
                check_rgb_value(value, MyCobotPro450DataException, class_name)
            elif parameter in ["gripper_id", "target_id"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 1 or value > 254:
                    raise MyCobotPro450DataException("The parameter {} only supports 1 ~ 254, but received {}".format(parameter, value))
            elif parameter in ["gripper_angle", "gripper_torque"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 100:
                    raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 100, but received {}".format(parameter, value))
            elif parameter in ["pressure_value"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 254:
                    raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 254, but received {}".format(parameter, value))
            elif parameter in ["current_value"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 100 or value > 300:
                    raise MyCobotPro450DataException("The parameter {} only supports 100 ~ 300, but received {}".format(parameter, value))
            elif parameter == "can_id":
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 1 or value > 65535:
                    raise MyCobotPro450DataException("The parameter {} only supports 1 ~ 65535, but received {}".format(parameter, value))
            elif parameter in ["baud_rate"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
            elif parameter in ["can_data", "data_485"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, list)
                if len(value) > 64:
                    raise MyCobotPro450DataException(
                        f"The parameter {parameter} list length exceeds 64, received {len(value)}")
                for v in value:
                    if not (0x00 <= v <= 0xFF):
                        raise MyCobotPro450DataException(
                            f"The parameter {parameter} value out of range (0x00~0xFF), received {hex(v)}")
            elif parameter in ["tool_main_version"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, str)
                if not re.fullmatch(r"\d+\.\d", str(value)):
                    raise MyCobotPro450DataException(
                        f"Invalid version format: '{value}', expected format like '1.1'")
                if float(value) < 1.0:
                    raise MyCobotPro450DataException(
                        f"Version must be >= 1.0, but received '{value}'")
            elif parameter == "screen_firmware_path":
                check_value_type(parameter, value_type, MyCobotPro450DataException, str)
                if not os.path.isfile(value):
                    raise MyCobotPro450DataException(
                        "Screen firmware file does not exist: {}".format(value)
                    )
                filename = os.path.basename(value)
                if not re.fullmatch(r"450_Screen_V\d+\.\d+\.\d+\.bin", filename):
                    raise MyCobotPro450DataException(
                        "Screen firmware filename must match "
                        "'450_Screen_Vx.y.z.bin', but received '{}'".format(
                            filename
                        )
                    )
            elif parameter == "screen_firmware_timeout":
                check_value_type(
                    parameter, value_type, MyCobotPro450DataException, (int, float)
                )
                if value <= 0:
                    raise MyCobotPro450DataException(
                        "Screen firmware timeout must be greater than 0, but "
                        "received {}".format(value)
                    )
            elif parameter in ["tool_modified_version"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 255:
                    raise MyCobotPro450DataException("The parameter {} only supports 0 ~ 255, but received {}".format(parameter, value))
            elif parameter in ["tool_coords", "world_coords"]:
                check_world_tool_coords(parameter, value, MyCobotPro450DataException)
            elif parameter in ["gripper_baud_rate"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 0 or value > 1:
                    raise MyCobotPro450DataException(
                        "The parameter {} only supports 0 ~ 1, but received {}".format(parameter, value))
            elif parameter in ["end_485_baud_rate"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                baud_list = [115200, 1000000, 2000000]
                if value not in baud_list:
                    raise MyCobotPro450DataException(
                        "The parameter {} only supports {}, but received {}".format(parameter, baud_list, value))
            elif parameter in ["timeout"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < 1 or value > 10000:
                    raise MyCobotPro450DataException(
                        "The parameter {} only supports 1 ~ 10000 ms, but received {}".format(parameter, value))
            elif parameter in ["motor_type"]:
                if isinstance(value, str):
                    try:
                        value = int(value, 16)  # 'A3C0' / 'a3c0' / '0xA3C0'
                    except ValueError:
                        raise MyCobotPro450DataException(f"motor_type '{value}' is not a valid hex string")
                if not isinstance(value, int):
                    raise MyCobotPro450DataException(
                        f"motor_type must be int or hex string, got {type(value)}")
                if not (0x0000 <= value <= 0xFFFF):
                    raise MyCobotPro450DataException(f"motor_type out of range: {hex(value)} (must be 0x0000~0xFFFF)")
                allowed_types = [0xA1C2, 0xA3C0]
                if value not in allowed_types:
                    raise MyCobotPro450DataException(
                        f"motor_type {hex(value)} not allowed. Must be one of: {[hex(x) for x in allowed_types]}")
            elif parameter in ["gripper_offset"]:
                check_value_type(parameter, value_type, MyCobotPro450DataException, int)
                if value < -5 or value > 5:
                    raise MyCobotPro450DataException("The parameter {} only supports -5 ~ 5, but received {}".format(parameter, value))

    elif class_name in ["ultraArmP340"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter == "id":
                check_0_or_1(parameter, value, [4, 7], value_type, ultraArmP340DataException, int)
            elif parameter in ["system_mode", "gripper_type"]:
                check_0_or_1(parameter, value, [1, 2], value_type, ultraArmP340DataException, int)
            elif parameter == "gripper_mode":
                check_0_or_1(parameter, value, [1, 2, 3], value_type, ultraArmP340DataException, int)
            elif parameter == "speed_mode":
                check_0_or_1(parameter, value, [0, 2], value_type, ultraArmP340DataException, int)
            elif parameter in ['mode', 'state', 'direction']:
                check_0_or_1(parameter, value, [0, 1], value_type, ultraArmP340DataException, int)
            elif parameter == 'joint_id':
                if value not in [1, 2, 3, 4]:
                    check_id(value, [1, 2, 3, 4], ultraArmP340DataException)
            elif parameter == 'axis_id':
                if value not in [1, 2, 3]:
                    raise ultraArmP340DataException(
                        "The axis_id not right, should be in [1, 2, 3], but received {}.".format(value))
            elif parameter == ["servo_restore", "set_motor_enabled"]:
                if value not in [1, 2, 3, 4, 5, 6, 254]:
                    raise MyCobotPro450DataException(
                        "The joint_id should be in [1,2,3,4,5,6,254], but received {}".format(value))
            elif parameter in ['angle']:
                joint_id = kwargs.get('joint_id', None)
                index = robot_limit[class_name]['joint_id'][joint_id - 1] - 1
                min_angle = robot_limit[class_name]["angles_min"]
                max_angle = robot_limit[class_name]["angles_max"]
                if value < min_angle[index] or value > max_angle[index]:
                    raise ultraArmP340DataException(
                        "angle value not right, should be {0} ~ {1}, but received {2}".format(
                            min_angle[index], max_angle[index],value))
            elif parameter == 'coord':
                coord_id = kwargs.get('coord_id', None)
                coord_map = {"X": 0, "Y": 1, "Z": 2, "E": 3}
                index = coord_map[coord_id]

                min_val = robot_limit[class_name]["coords_min"][index]
                max_val = robot_limit[class_name]["coords_max"][index]

                if not (min_val <= value <= max_val):
                    raise ultraArmP340DataException(
                        f"Coordinate {coord_id} out of range: should be {min_val} ~ {max_val}, but received {value}")
            elif parameter == 'coord_id':
                check_value_type(parameter, value_type, ultraArmP340DataException, str)
                if value not in ["X", "Y", "Z", "E"]:
                    raise ultraArmP340DataException(
                        f"coord_id must be 'X', 'Y', or 'Z' or 'E', but received {value}")
            elif parameter == 'speed':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)

                if not (1 <= value <= 200):
                    raise ultraArmP340DataException(
                        "Speed out of range, should be 1 ~ 200, but received {}".format(value))
            elif parameter == 'wait_time':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if not 1 <= value <= 65535:
                    raise ultraArmP340DataException(
                        "wait time value not right, should be 1 ~ 65535, the error time is {}".format(value))
            elif parameter == 'p_value':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if not 0 <= value <= 255:
                    raise ultraArmP340DataException(
                        "pwm value not right, should be 0 ~ 255, the error p_value is {}".format(value))
            elif parameter == 'gripper_value':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if not 0 <= value <= 100:
                    raise ultraArmP340DataException(
                        "gripper value not right, should be 0 ~ 100, the error gripper_value is {}".format(value))
            elif parameter == 'gripper_position':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if not 1 <= value <= 2047:
                    raise ultraArmP340DataException(
                        "gripper position not right, should be 1 ~ 2047, the error gripper_position is {}".format(value))
            elif parameter == 'gripper_speed':
                gripper_type_value = kwargs.get('gripper_type', None)
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if gripper_type_value == 1:
                    if not 1 <= value <= 1500:
                        raise ultraArmP340DataException(
                            "Non-force-controlled gripper speed not right, should be 1 ~ 1500, the error gripper_speed is {}".format(value))
                else:
                    if not 1 <= value <= 65:
                        raise ultraArmP340DataException(
                            "force-controlled gripper speed not right, should be 1 ~ 65, the error gripper_speed is {}".format(value))
            elif parameter == 'address':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if not 7 <= value <= 69:
                    raise ultraArmP340DataException(
                        "address not right, should be 7 ~ 69, the error address is {}".format(value))
            elif parameter == 'get_address':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if not 0 <= value <= 69:
                    raise ultraArmP340DataException(
                        "get address not right, should be 0 ~ 69, the error address is {}".format(value))
            elif parameter == 'system_value':
                check_value_type(parameter, value_type, ultraArmP340DataException, int)
                if not 0 <= value <= 4096:
                    raise ultraArmP340DataException(
                        "system value not right, should be 0 ~ 4096, the error system value is {}".format(value))
            elif parameter == "angles":
                if not isinstance(value, list):
                    raise ultraArmP340DataException("`angles` must be a list, but the received {}".format(type(value)))
                if len(value) not in [3, 4]:
                    raise ultraArmP340DataException(
                        "The length of `angles` must be 3 or 4, but received length is {}".format(len(value)))
                min_angle = robot_limit[class_name]["angles_min"]
                max_angle = robot_limit[class_name]["angles_max"]
                for idx, angle in enumerate(value):
                    if not min_angle[idx] <= angle <= max_angle[idx]:
                        raise ultraArmP340DataException(
                            "Has invalid angle value, error on index {0}. Received {3} but angle should be {1} ~ {2}.".format(
                                idx, min_angle[idx], max_angle[idx], angle))
            elif parameter == "radians":
                if not isinstance(value, list):
                    raise ultraArmP340DataException("`angles` must be a list, but the received {}".format(type(value)))
                if len(value) not in [3, 4]:
                    raise ultraArmP340DataException(
                        "The length of `radians` must be 3 or 4, but received length is {}".format(len(value)))
                min_radian = [-2.6179, -0.3490, -0.0872, -3.1241]
                max_radian = [2.9670, 1.5707, 1.9198, 3.1241]
                for idx, radian in enumerate(value):
                    if not min_radian[idx] <= radian <= max_radian[idx]:
                        raise ultraArmP340DataException(
                            "Has invalid radian value, error on index {0}. Received {3} but radian should be {1} ~ {2}.".format(
                                idx, min_radian[idx], max_radian[idx], radian))
            elif parameter == 'pose_coords':
                if not isinstance(value, list):
                    raise ultraArmP340DataException(
                        "`{}` must be a list, but the received {}".format(parameter, type(value)))
                if len(value) not in [3, 4]:
                    raise ultraArmP340DataException(
                        "The length of `{}` must be 3 or 4, but the received length is {}".format(parameter, len(value)))
                min_coord = robot_limit[class_name]["coords_min"]
                max_coord = robot_limit[class_name]["coords_max"]
                for idx, coord in enumerate(value):
                    if not min_coord[idx] <= coord <= max_coord[idx]:
                        raise ultraArmP340DataException(
                            "Has invalid coord value, error on index {0}, received {3}, but coord should be {1} ~ {2}.".format(
                                idx, min_coord[idx], max_coord[idx], coord))
            elif parameter == 'coords':
                if not isinstance(value, list):
                    raise ultraArmP340DataException(
                        "`{}` must be a list, but the received {}".format(parameter, type(value)))
                if len(value) not in [3, 4]:
                    raise ultraArmP340DataException(
                        "The length of `{}` must be 3 or 4, but the received length is {}".format(parameter, len(value)))
                min_coord = robot_limit[class_name]["coords_min"]
                max_coord = robot_limit[class_name]["coords_max"]
                for idx, coord in enumerate(value):
                    if not min_coord[idx] <= coord <= max_coord[idx]:
                        raise ultraArmP340DataException(
                            "Has invalid coord value, error on index {0}, received {3}, but coord should be {1} ~ {2}.".format(
                                idx, min_coord[idx], max_coord[idx], coord))
            elif parameter == 'filename':
                if not isinstance(value, str):
                    raise ultraArmP340DataException(
                        "Parameter `filename` must be a string, but received {}".format(type(value)))

                if not os.path.isfile(value):
                    raise ultraArmP340DataException("The file '{}' does not exist".format(value))

                if not value.lower().endswith((".gcode", ".ngc", ".nc")):
                    raise ultraArmP340DataException(
                        "Unsupported file format, please use .gcode, .ngc, or .nc, but received {}".format(value))

    elif class_name in ["UltraArmP1", "UltraArmP1Socket", "UltraArmP1Bluetooth"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            value_type = type(value)
            if parameter in ["joint_id"]:
                if value not in [1, 2, 3, 4]:
                    check_id(value, [1, 2, 3, 4], ultraArmP1DataException)
            elif parameter in ["axis_id", "jog_coord_id"]:
                if value not in [1, 2, 3, 4]:
                    raise ultraArmP1DataException(
                        f"The axis_id not right, should be in [1, 2, 3, 4], but received {value}."
                    )
            elif parameter == ["servo_restore", "set_motor_enabled"]:
                if value not in [1, 2, 3, 4, 5, 6, 254]:
                    raise MyCobotPro450DataException(
                        f"The joint_id should be in [1,2,3,4,5,6,254], but received {value}"
                    )
            elif parameter in ["angle"]:
                joint_id = kwargs.get("joint_id", None)
                index = robot_limit[class_name]["joint_id"][joint_id - 1] - 1
                min_angle = robot_limit[class_name]["angles_min"]
                max_angle = robot_limit[class_name]["angles_max"]
                if value < min_angle[index] or value > max_angle[index]:
                    raise ultraArmP1DataException(
                        f"angle value not right, should be {min_angle[index]} ~ {max_angle[index]}, but received {value}"
                    )
            elif parameter == "coord":
                coord_id = kwargs.get("coord_id", None)
                coord_map = {"X": 0, "Y": 1, "Z": 2, "R": 3}
                index = coord_map[coord_id]

                min_val = robot_limit[class_name]["coords_min"][index]
                max_val = robot_limit[class_name]["coords_max"][index]

                if not (min_val <= value <= max_val):
                    raise ultraArmP1DataException(
                        f"Coordinate {coord_id} out of range: should be {min_val} ~ {max_val}, but received {value}"
                    )
            elif parameter == "coord_id":
                check_value_type(
                    parameter, value_type, ultraArmP1DataException, str
                )
                if value not in ["X", "Y", "Z", 'R']:
                    raise ultraArmP1DataException(
                        f"coord_id must be 'X', 'Y', 'Z', or 'R', but received {value}"
                    )
            elif parameter == "speed":
                check_value_type(
                    parameter, value_type, ultraArmP1DataException, int
                )

                if not (1 <= value <= 100):
                    raise ultraArmP1DataException(
                        f"Speed out of range, should be 1 ~ 100, but received {value}"
                    )
            elif parameter == "joint_acc":
                check_value_type(
                    parameter, value_type, ultraArmP1DataException, (int, float)
                )

                if not (1 <= value <= 600):
                    raise ultraArmP1DataException(
                        f"joint_acc out of range, should be 1 ~ 600, but received {value}"
                    )
            elif parameter == "wait_time":
                check_value_type(
                    parameter, value_type, ultraArmP1DataException, int
                )
                if not 1 <= value <= 65535:
                    raise ultraArmP340DataException(
                        f"wait time value not right, should be 1 ~ 65535, the error time is {value}"
                    )
            elif parameter == "angles":
                if not isinstance(value, list):
                    raise ultraArmP1DataException(
                        f"`angles` must be a list, but the received {type(value)}"
                    )
                if len(value) not in [3, 4]:
                    raise ultraArmP1DataException(
                        f"The length of `angles` must be 3 or 4, but received length is {len(value)}"
                    )
                min_angle = robot_limit[class_name]["angles_min"]
                max_angle = robot_limit[class_name]["angles_max"]
                for idx, angle in enumerate(value):
                    if not min_angle[idx] <= angle <= max_angle[idx]:
                        raise ultraArmP1DataException(
                            f"Has invalid angle value, error on index {idx}. Received {angle} but angle should be {min_angle[idx]} ~ {max_angle[idx]}."
                        )
            elif parameter == "coords":
                if not isinstance(value, list):
                    raise ultraArmP1DataException(
                        f"`{parameter}` must be a list, but the received {type(value)}"
                    )
                if len(value) not in [3, 4]:
                    raise ultraArmP1DataException(
                        f"The length of `{parameter}` must be 3 or 4, but the received length is {len(value)}"
                    )
                min_coord = robot_limit[class_name]["coords_min"]
                max_coord = robot_limit[class_name]["coords_max"]
                for idx, coord in enumerate(value):
                    if not min_coord[idx] <= coord <= max_coord[idx]:
                        raise ultraArmP1DataException(
                            f"Has invalid coord value, error on index {idx}, received {coord}, but coord should be {min_coord[idx]} ~ {max_coord[idx]}."
                        )
            elif parameter == "increment_angle":
                joint_id = kwargs.get("joint_id", None)
                index = robot_limit[class_name]["joint_id"][joint_id - 1] - 1
                span = abs(
                    robot_limit[class_name]["angles_max"][index]
                    - robot_limit[class_name]["angles_min"][index]
                )

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise ultraArmP1DataException(
                        f"increment angle value not right, should be {increment_min} ~ {increment_max}, but received {value}"
                    )

            elif parameter == "increment_coord":
                jog_coord_id = kwargs.get("jog_coord_id", None)
                index = (
                        robot_limit[class_name]["jog_coord_id"][jog_coord_id - 1] - 1
                )  # Get the index based on the ID
                span = abs(
                    robot_limit[class_name]["coords_max"][index]
                    - robot_limit[class_name]["coords_min"][index]
                )

                increment_min = -span
                increment_max = span
                if value < increment_min or value > increment_max:
                    raise ultraArmP1DataException(
                        f"Coordinate increment value not right, should be {increment_min} ~ {increment_max}, but received {value}"
                    )
            elif parameter == "jog_speed":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)

                if not (1 <= value <= 100):
                    raise ultraArmP1DataException(
                        f"Speed out of range, should be 1 ~ 100, but received {value}")
            elif parameter in ["direction", "state", "pin_signal", "basic_pin_status"]:
                check_0_or_1(parameter, value, [0, 1], value_type, ultraArmP1DataException, int)
            elif parameter == "gripper_speed":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)

                if not (1 <= value <= 100):
                    raise ultraArmP1DataException(
                        f"gripper_speed out of range, should be 1 ~ 100, but received {value}")
            elif parameter == "gripper_angle":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)

                if not (1 <= value <= 100):
                    raise ultraArmP1DataException(
                        f"gripper_angle out of range, should be 1 ~ 100, but received {value}")
            elif parameter in ["gripper_addr"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (1 <= value <= 69):
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 1 ~ 69, but received {value}")
            elif parameter in ["gripper_mode"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if value not in [1, 2]:
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 1 ~ 2, but received {value}")

            elif parameter in ["parameter_value"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (0 <= value <= 65535):
                    raise ultraArmP1DataException(
                        f"The parameter_value only supports 0 ~ 65535, but received {value}")
            elif parameter in ["pump_state", "spi_state"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if value not in [0, 1, 2]:
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 0 ~ 2, but received {value}")
            elif parameter in ["end_pin_no", "color_id"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if value not in [1, 2, 3, 4]:
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 1 ~ 4, but received {value}")
            elif parameter in ["set_end_pin_no"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if value not in [3, 4]:
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 3 ~ 4, but received {value}")
            elif parameter in ["basic_pin_no"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (1 <= value <= 10):
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 1 ~ 10, but received {value}")
            elif parameter in ["p_value"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (0 <= value <= 255):
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 0 ~ 255, but received {value}")
            elif parameter in ["session_id", "package_id"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (0 <= value <= 255):
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 0 ~ 255, but received {value}")
            elif parameter == "pause_time":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (1 <= value <= 1000):
                    raise ultraArmP1DataException(
                        f"The parameter pause_time only supports 1 ~ 1000, but received {value}")
            elif parameter == "data_state":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if value not in [0, 1]:
                    raise ultraArmP1DataException(
                        f"The parameter data_state only supports 0 or 1, but received {value}")
            elif parameter == "data_addr":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (0 <= value <= 125):
                    raise ultraArmP1DataException(
                        f"The parameter data_addr only supports 0 ~ 125, but received {value}")
            elif parameter == "register_addr":
                if not isinstance(value, (int, str)):
                    raise ultraArmP1DataException(
                        f"The parameter register_addr must be an integer or hex string, but received {type(value)}")
                try:
                    register_value = int(value, 16) if isinstance(value, str) else value
                except ValueError:
                    raise ultraArmP1DataException(
                        f"The parameter register_addr must be an integer or hex string, but received {value}")
                if not (0 <= register_value <= 65535):
                    raise ultraArmP1DataException(
                        f"The parameter register_addr only supports 0 ~ 65535, but received {value}")
            elif parameter == "data_len":
                if not isinstance(value, (int, str)):
                    raise ultraArmP1DataException(
                        f"The parameter data_len must be an integer or hex string, but received {type(value)}")
                try:
                    data_len_value = int(value, 16) if isinstance(value, str) else value
                except ValueError:
                    raise ultraArmP1DataException(
                        f"The parameter data_len must be an integer or hex string, but received {value}")
                if not (0 <= data_len_value <= 255):
                    raise ultraArmP1DataException(
                        f"The parameter data_len only supports 0 ~ 255, but received {value}")
            elif parameter == "i2c_data":
                if len(value) > 32:
                    raise ultraArmP1DataException(
                        f"The parameter i2c_data length only supports 0 ~ 32 bytes, but received {len(value)}")
                for item in value:
                    if not isinstance(item, (int, str)):
                        raise ultraArmP1DataException(
                            f"The parameter i2c_data item must be an integer or hex string, but received {type(item)}")
                    try:
                        item_value = int(item, 16) if isinstance(item, str) else item
                    except ValueError:
                        raise ultraArmP1DataException(
                            f"The parameter i2c_data item must be an integer or hex string, but received {item}")
                    if not (0 <= item_value <= 255):
                        raise ultraArmP1DataException(
                            f"The parameter i2c_data item only supports 0 ~ 255, but received {item}")
            elif parameter in ["baud_rate"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if value not in [115200, 1000000]:
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 115200 and 1000000, but received {value}")
            elif parameter in ["number_data"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (0 <= value <= 49):
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 0 ~ 49, but received {value}")

            elif parameter in ["joint_number"]:
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (0 <= value <= 4):
                    raise ultraArmP1DataException(
                        f"The parameter {parameter} only supports 0 ~ 4, but received {value}")
            elif parameter == "filename":
                if not isinstance(value, str):
                    raise ultraArmP1DataException(
                        f"Parameter `filename` must be a string, but received {type(value)}"
                    )

                if not os.path.isfile(value):
                    raise ultraArmP1DataException(
                        f"The file '{value}' does not exist"
                    )

                if not value.lower().endswith((".gcode", ".ngc", ".nc")):
                    raise ultraArmP1DataException(
                        f"Unsupported file format, please use .gcode, .ngc, or .nc, but received {value}"
                    )
            elif parameter == 'wifi_name':
                check_value_type(parameter, value_type, ultraArmP1DataException, str)
                if value == "" :
                    raise ultraArmP1DataException(
                        f"The length of the parameter wifi_name must be greater than 0 characters and cannot be empty, but the received length is {len(value)}")
            elif parameter == "password":
                check_value_type(parameter, value_type, ultraArmP1DataException, (str, type(None)))
                if value is not None and value != "" and not (8 <= len(value) <= 15):
                    raise ultraArmP1DataException(
                        f"The parameter password length must be 8 to 15 characters, but received len {len(value)}")
            elif parameter == "download_filename":
                if not isinstance(value, str):
                    raise ultraArmP1DataException(
                        f"Parameter `download_filename` must be a string, but received {type(value)}")

                if not os.path.isfile(value):
                    raise ultraArmP1DataException(
                        f"The file '{value}' does not exist")

                if not value.lower().endswith((".bin")):
                    raise ultraArmP1DataException(
                        f"Unsupported file format, please use .bin, but received {value}")
                # Must use fixed firmware filename
                if os.path.basename(value).lower() != "upstm32.bin":
                    raise ultraArmP1DataException(
                        f"Firmware filename must be 'upstm32.bin', but received '{os.path.basename(value)}'")
            elif parameter == "conveyor_speed":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)

                if not (1 <= value <= 125):
                    raise ultraArmP1DataException(
                        f"Speed out of range, should be 1 ~ 125, but received {value}")
            elif parameter == "conveyor_distance":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)

                if not (0 <= value <= 1200):
                    raise ultraArmP1DataException(
                        f"Speed out of range, should be 0 ~ 1200, but received {value}")
            elif parameter == 'rgb':
                check_rgb_value(value, ultraArmP1DataException, class_name)
            elif parameter == "sn_code":
                if not isinstance(value, str):
                    raise ultraArmP1DataException(
                        f"Parameter `sn_code` must be a string, but received {type(value)}")
                if not re.fullmatch(r"ERUAP\d{11}", value):
                    raise ultraArmP1DataException(
                        "Parameter `sn_code` must use the format "
                        f"'ERUAP' followed by 11 digits, but received '{value}'")
            elif parameter == "robot_id":
                if not isinstance(value, str):
                    raise ultraArmP1DataException(
                        f"Parameter `robot_id` must be a string, but received {type(value)}")
                if len(value) != 3:
                    raise ultraArmP1DataException(
                        f"Parameter `robot_id` length must be 3 digits, but received '{len(value)}'")
                # Must contain only numbers
                if not value.isdigit():
                    raise ultraArmP1DataException(
                        f"Parameter `robot_id` must contain only digits, but received '{value}'")
                # Range check: 001 ~ 254
                robot_id = int(value)
                if robot_id < 1 or robot_id > 254:
                    raise ultraArmP1DataException(
                        f"Parameter `robot_id` must be in range 001-254, but received '{value}'")
            elif parameter == "servo_id":
                if value not in [0, 1, 2, 3, 4]:
                    raise ultraArmP1DataException(
                        f"The servo_id not right, should be in [0, 1, 2, 3, 4], but received {value}."
                    )
            elif parameter == 'threshold_value':
                check_value_type(parameter, value_type, ultraArmP1DataException, (int,float))
                if not (0.5 <= value <= 30):
                    raise ultraArmP1DataException(
                        f"threshold_value out of range, should be 0.5 ~ 30, but received {value}")
            elif parameter == "sensor_type":
                check_value_type(parameter, value_type, ultraArmP1DataException, int)
                if not (1 <= value <= 7):
                    raise ultraArmP1DataException(
                        f"The sensor type not right, should be 1 ~ 7, but received {value}."
                    )


    elif class_name in ["MyAGVPlus", "MyAGVPlusSocket", "MyAGVPlusApi"]:
        for parameter in parameter_list[1:]:
            value = kwargs.get(parameter, None)
            if parameter in ["motor_id", "single_motor_id", "state", "mode", "pin", "pump_pin", "communication_state"]:
                if value not in robot_limit[class_name][parameter]:
                    raise MyAgvDataException(
                        f"The {parameter} must be in {robot_limit[class_name][parameter]}, but received {value}"
                    )
            elif parameter == "speed":
                v_str = str(value)
                if '.' in v_str and len(v_str.split('.')[-1]) > 2:
                    raise MyAgvDataException(f"move speed must have at most 2 decimal places, got {value}")
                if not (robot_limit[class_name]["speed_min"] <= float(value) <= robot_limit[class_name]["speed_max"]):
                    raise MyAgvDataException(f"move speed must be between {robot_limit[class_name]['speed_min']} and {robot_limit[class_name]['speed_max']} m/s, got {value}")
            elif parameter == "angular_speed":
                v_str = str(value)
                if '.' in v_str and len(v_str.split('.')[-1]) > 2:
                    raise MyAgvDataException(f"turn angular speed must have at most 2 decimal places, got {value}")
                if not (robot_limit[class_name]["angular_speed_min"] <= float(value) <= robot_limit[class_name]["angular_speed_max"]):
                    raise MyAgvDataException(f"turn angular speed must be between {robot_limit[class_name]['angular_speed_min']} and {robot_limit[class_name]['angular_speed_max']} rad/s, got {value}")

def restrict_serial_port(func):
    """
    装饰器，用于限制特定串口号、socket的函数调用。
    """
    @functools.wraps(func)
    def wrapper(self, *args, **kwargs):
        try:
            if hasattr(self, '_serial_port'):
                if self._serial_port.port not in ["/dev/left_arm", "/dev/right_arm"]:
                    raise MercuryRobotException(f"The {func.__name__} function cannot be called. This function is only applicable to the Mercury dual-arm robot.")
            elif hasattr(self, 'sock'):
                if not isinstance(self.sock, socket.socket):
                    raise MercuryRobotException(
                        f"The {func.__name__} function cannot be called. The connection must be a valid socket.")
            return func(self, *args, **kwargs)
        except MercuryRobotException as e:
            e = traceback.format_exc()
            print(f"MercuryRobotException: {e}")
    return wrapper
