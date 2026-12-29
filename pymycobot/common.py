# coding=utf-8

from __future__ import division
import time
import struct
import logging
import sys
import platform
import socket
from ipaddress import IPv4Address

import serial
from pymycobot.robot_info import Robot320Info
from pymycobot.language import get_local_language

from pymycobot.log import setup_logging
from pymycobot.error import MAX_BASIC_I2C_DATA_LEN, calibration_parameters


class ProGripper(object):
    SET_GRIPPER_ANGLE = 11
    GET_GRIPPER_ANGLE = 12
    SET_GRIPPER_CALIBRATION = 13
    GET_GRIPPER_STATUS = 14
    SET_GRIPPER_TORQUE = 27
    GET_GRIPPER_TORQUE = 28
    SET_GRIPPER_SPEED = 32
    GET_GRIPPER_SPEED = 33
    SET_GRIPPER_ABS_ANGLE = 36
    SET_GRIPPER_PAUSE = 37
    SET_GRIPPER_RESUME = 38
    SET_GRIPPER_STOP = 39
    SET_GRIPPER_ANGLES = 45

    MODBUS_GET_FIRMWARE_VERSION = 0x01
    MODBUS_GET_FIRMWARE_MODIFY_VERSION = 0x02
    MODBUS_SET_ID = 0x03
    MODBUS_GET_ID = 0x04
    MODBUS_SET_ANGLE = 0x0B
    MODBUS_GET_ANGLE = 0x0C
    MODBUS_SET_CALIBRATION = 0x0D
    MODBUS_GET_STATUS = 0x0E
    MODBUS_SET_ENABLED = 0x0A
    MODBUS_SET_TORQUE = 0x1B
    MODBUS_GET_TORQUE = 0x1C
    MODBUS_SET_SPEED = 0x20
    MODBUS_GET_SPEED = 0x21
    MODBUS_SET_ABS_ANGLE = 0x24
    MODBUS_SET_IO_OPEN_ANGLE = 0x1E
    MODBUS_GET_IO_OPEN_ANGLE = 0x22
    MODBUS_SET_IO_CLOSE_ANGLE = 0x1F
    MODBUS_GET_IO_CLOSE_ANGLE = 0x23
    MODBUS_SET_MINI_PRESSURE = 0x19
    MODBUS_GET_MINI_PRESSURE = 0x1A
    MODBUS_SET_PROTECTION_CURRENT = 0x2B
    MODBUS_GET_PROTECTION_CURRENT = 0x2C
    MODBUS_SET_MODE = 0x2F
    MODBUS_GET_BAUD_RATE = 0x06
    MODBUS_SET_BAUD_RATE = 0x05

class MyHandGripper(object):
    GET_HAND_MAJOR_FIRMWARE_VERSION = 1
    GET_HAND_MINOR_FIRMWARE_VERSION = 2
    SET_HAND_GRIPPER_ID = 3
    GET_HAND_GRIPPER_ID = 4
    SET_HAND_GRIPPER_ENABLED = 0x0A
    SET_HAND_GRIPPER_ANGLE = 0x0B
    GET_HAND_GRIPPER_ANGLE = 0x0C
    SET_HAND_GRIPPER_CALIBRATION = 0x0D
    GET_HAND_GRIPPER_STATUS = 0x0E
    SET_HAND_GRIPPER_P = 0x0F
    GET_HAND_GRIPPER_P = 0x10
    SET_HAND_GRIPPER_D = 0x11
    GET_HAND_GRIPPER_D = 0x12
    SET_HAND_GRIPPER_I = 0x13
    GET_HAND_GRIPPER_I = 0x14
    SET_HAND_GRIPPER_CLOCKWISE = 0x15
    GET_HAND_GRIPPER_CLOCKWISE = 0x16
    SET_HAND_GRIPPER_COUNTERCLOCKWISE = 0x17
    GET_HAND_GRIPPER_COUNTERCLOCKWISE = 0x18
    SET_HAND_GRIPPER_MIN_PRESSURE = 0x19
    GET_HAND_GRIPPER_MIN_PRESSURE = 0x1A
    SET_HAND_GRIPPER_TORQUE = 0x1B
    GET_HAND_GRIPPER_TORQUE = 0x1C
    SET_HAND_GRIPPER_SPEED = 0x20
    GET_HAND_GRIPPER_DEFAULT_SPEED = 0x21
    SET_HAND_GRIPPER_ANGLES = 0x2D
    GET_HAND_SINGLE_PRESSURE_SENSOR = 0x2E
    GET_HAND_ALL_PRESSURE_SENSOR = 0x2F
    GET_HAND_ALL_ANGLES = 0x32
    # SET_HAND_GRIPPER_PINCH_ACTION = 0x33
    SET_HAND_GRIPPER_PINCH_ACTION_SPEED_CONSORT = 0x34
    GET_HAND_GRIPPER_ROBOT_MODEL = 0x35


class FingerGripper(object):
    GET_HAND_MAJOR_FIRMWARE_VERSION = 1
    GET_HAND_MINOR_FIRMWARE_VERSION = 2
    SET_HAND_GRIPPER_ID = 3
    GET_HAND_GRIPPER_ID = 4
    SET_HAND_GRIPPER_ENABLED = 0x0A
    SET_HAND_GRIPPER_ANGLE = 0x0B
    GET_HAND_GRIPPER_ANGLE = 0x0C
    SET_HAND_GRIPPER_CALIBRATION = 0x0D
    GET_HAND_GRIPPER_STATUS = 0x0E
    SET_HAND_GRIPPER_P = 0x0F
    GET_HAND_GRIPPER_P = 0x10
    SET_HAND_GRIPPER_D = 0x11
    GET_HAND_GRIPPER_D = 0x12
    SET_HAND_GRIPPER_I = 0x13
    GET_HAND_GRIPPER_I = 0x14
    SET_HAND_GRIPPER_CLOCKWISE = 0x15
    GET_HAND_GRIPPER_CLOCKWISE = 0x16
    SET_HAND_GRIPPER_COUNTERCLOCKWISE = 0x17
    GET_HAND_GRIPPER_COUNTERCLOCKWISE = 0x18
    SET_HAND_GRIPPER_MIN_PRESSURE = 0x19
    GET_HAND_GRIPPER_MIN_PRESSURE = 0x1A
    SET_HAND_GRIPPER_TORQUE = 0x1B
    GET_HAND_GRIPPER_TORQUE = 0x1C
    SET_HAND_GRIPPER_SPEED = 0x20
    GET_HAND_GRIPPER_DEFAULT_SPEED = 0x21
    SET_HAND_GRIPPER_ANGLES = 0x2D
    GET_HAND_SINGLE_PRESSURE_SENSOR = 0x2E
    GET_HAND_ALL_PRESSURE_SENSOR = 0x2F
    GET_HAND_ALL_ANGLES = 0x32
    SET_HAND_GRIPPER_PINCH_ACTION = 0x33
    SET_HAND_GRIPPER_PINCH_ACTION_SPEED_CONSORT = 0x34
    GET_HAND_GRIPPER_MODEL = 0x35


class ProtocolCode(object):
    # BASIC
    HEADER = 0xFE
    FOOTER = 0xFA

    # System status
    ROBOT_VERSION = 0x01
    MODIFY_VERSION = 0x01
    SOFTWARE_VERSION = 0x02
    GET_ROBOT_ID = 0x03
    OVER_LIMIT_RETURN_ZERO = 0x04
    SET_ROBOT_ID = 0x04
    CLEAR_COMMAND_QUEUE = 0x05
    CHECK_ASYNC_OR_SYNC = 0x06
    GET_TOOL_MODIFY_VERSION = 0x06
    GET_ERROR_INFO = 0x07
    CLEAR_ERROR_INFO = 0x08
    GET_ATOM_VERSION = 0x09
    GET_ATOM_MODIFY_VERSION = 0x06

    CLEAR_ZERO_POS = 0x0A
    SET_MONITOR_STATE = 0x0A
    SET_SERVO_CW = 0x0B
    GET_MONITOR_STATE = 0x0B
    GET_SERVO_CW = 0x0C
    CLEAR_WAIST_QUEUE = 0x0D
    SET_LIMIT_SWITCH = 0x0E
    GET_LIMIT_SWITCH = 0x0F

    SET_POS_SWITCH = 0x0B
    GET_POS_SWITCH = 0x0C
    GET_COMMAND_QUEUE = 0x0C

    SetHTSGripperTorque = 0x35
    GetHTSGripperTorque = 0x36
    GetGripperProtectCurrent = 0x37
    JOG_INCREMENT_BASE_COORD = 0x37
    InitGripper = 0x38
    SetGripperProtectCurrent = 0x39
    PRO450_SET_MACHINE_VERSION = 0x38
    PRO450_GET_MACHINE_VERSION = 0x39
    GET_FUSION_PARAMETERS = 0x4e
    SET_FUSION_PARAMETERS = 0x4f

    # Overall status
    POWER_ON = 0x10
    POWER_OFF = 0x11
    IS_POWER_ON = 0x12
    RELEASE_ALL_SERVOS = 0x13
    SET_MOTOR_ENABLED = 0x13
    IS_CONTROLLER_CONNECTED = 0x14
    READ_NEXT_ERROR = 0x15
    SET_FRESH_MODE = 0x16
    GET_FRESH_MODE = 0x17
    GET_ROBOT_STATUS = 0x19
    SET_FREE_MODE = 0x1A
    IS_FREE_MODE = 0x1B
    COBOTX_GET_ANGLE = 0x1C
    IS_CONTROLLER_BUTTON_PRESSED = 0x1C
    POWER_ON_ONLY = 0x1D
    SET_VISION_MODE = 0x1D
    SET_CONTROL_MODE = 0x1E
    GET_CONTROL_MODE = 0x1F
    FOCUS_ALL_SERVOS = 0x18
    GO_ZERO = 0x19
    SET_BREAK = 0x19

    # MDI MODE AND OPERATION
    GET_ANGLES = 0x20
    SEND_ANGLE = 0x21
    SEND_ANGLES = 0x22
    GET_COORDS = 0x23
    SEND_COORD = 0x24
    SEND_COORDS = 0x25
    PAUSE = 0x26
    IS_PAUSED = 0x27
    RESUME = 0x28
    STOP = 0x29
    IS_IN_POSITION = 0x2A
    IS_MOVING = 0x2B
    GET_ANGLE = 0x2C
    GET_COORD = 0x2D
    SEND_ANGLES_AUTO = 0x2E
    GET_SOLUTION_ANGLES = 0x2E
    WRITE_ANGLE_TIME = 0x2E
    WRITE_WAIST_SYNC = 0x2E
    SET_SOLUTION_ANGLES = 0x2F

    # JOG MODE AND OPERATION
    JOG_ANGLE = 0x30
    JOG_ABSOLUTE = 0x31
    JOG_COORD = 0x32
    JOG_INCREMENT = 0x33
    JOG_INCREMENT_COORD = 0x34

    JOG_STOP = 0x34
    JOG_INCREMENT_COORD = 0x34

    COBOTX_GET_SOLUTION_ANGLES = 0x35
    COBOTX_SET_SOLUTION_ANGLES = 0x36
    JOG_BASE_INCREMENT_COORD = 0x37

    SET_ENCODER = 0x3A
    GET_ENCODER = 0x3B
    SET_ENCODERS = 0x3C
    GET_ENCODERS = 0x3D
    SET_ENCODERS_DRAG = 0x3E

    # RUNNING STATUS AND SETTINGS
    GET_SPEED = 0x40
    SET_SPEED = 0x41
    GET_FEED_OVERRIDE = 0x42
    GET_DRAG_FIFO = 0x44
    SET_DRAG_FIFO = 0x45
    GET_DRAG_FIFO_LEN = 0x46
    IS_DRAG_FIFO_EMPTY = 0x47
    GET_MAX_ACC = 0x42
    SET_MAX_ACC = 0x43
    GET_ACCELERATION = 0x44
    GET_DRAG_FIFO = 0x44
    SET_DRAG_FIFO = 0x45
    SET_ACCELERATION = 0x45
    GET_DRAG_FIFO_LEN = 0x46
    GET_JOINT_MIN_ANGLE = 0x4A
    GET_JOINT_MAX_ANGLE = 0x4B
    SET_JOINT_MIN = 0x4C
    SET_JOINT_MAX = 0x4D

    # SERVO CONTROL
    IS_SERVO_ENABLE = 0x50
    IS_ALL_SERVO_ENABLE = 0x51
    SET_SERVO_DATA = 0x52
    GET_SERVO_DATA = 0x53
    SET_SERVO_CALIBRATION = 0x54
    JOINT_BRAKE = 0x55
    RELEASE_SERVO = 0x56
    FOCUS_SERVO = 0x57
    SET_GRIPPER_ENABLED = 0x58
    GET_ZERO_POS = 0x59
    IS_INIT_CALIBRATION = 0x5A

    # ATOM IO
    SET_PIN_MODE = 0x60
    SET_DIGITAL_OUTPUT = 0x61
    GET_DIGITAL_INPUT = 0x62
    GET_DIGITAL_INPUTS = 0X5F
    SET_PWM_MODE = 0x63
    SET_PWM_OUTPUT = 0x64
    FLASH_TOOL_FIRMWARE = 0x64
    GET_GRIPPER_VALUE = 0x65
    SET_GRIPPER_STATE = 0x66
    SET_GRIPPER_VALUE = 0x67
    SET_GRIPPER_CALIBRATION = 0x68
    IS_GRIPPER_MOVING = 0x69
    SET_COLOR = 0x6A
    IS_TOOL_BTN_CLICKED = 0x6b
    SET_GRIPPER_TORQUE = 0x6F
    IS_BTN_CLICKED = 0x6F
    SET_COLOR_MYARM = 0x70
    SET_ELECTRIC_GRIPPER = 0x6B
    INIT_ELECTRIC_GRIPPER = 0x6C
    SET_GRIPPER_MODE = 0x6D
    GET_GRIPPER_MODE = 0x6E

    GET_ACCEI_DATA = 0x73
    SET_COLLISION_MODE = 0x74
    GET_COLLISION_MODE = 0xFD
    SET_COLLISION_THRESHOLD = 0x75
    GET_COLLISION_THRESHOLD = 0x76
    SET_TORQUE_COMP = 0x77
    GET_TORQUE_COMP = 0x78
    GET_VR_MODE = 0x79
    SET_VR_MODE = 0x7A
    PRO450_GET_DIGITAL_INPUTS = 0x7B
    GET_MODEL_DIRECTION = 0x7C
    SET_MODEL_DIRECTION = 0x7D
    GET_FILTER_LEN = 0x7E
    SET_FILTER_LEN = 0x7F

    SET_SERIAL_BAUD = 0x9D
    GET_SERIAL_BAUD = 0x9E

    # Set Debug Log for Pro450
    SET_DEBUG_LOG_MODE = 0x68
    GET_DEBUG_LOG_MODE = 0x69
    SET_TOOL_SERIAL_TIMEOUT = 0xB9
    SET_TOOL_485_BAUD_RATE = 0xB8
    GET_TOOL_485_BAUD_RATE_TIMEOUT = 0xBA

    # Basic
    SET_BASIC_OUTPUT = 0xA0
    GET_BASIC_INPUT = 0xA1
    GET_BASE_INPUT = 0xA2
    MERCURY_ROBOT_STATUS = 0xA2
    MERCURY_ERROR_COUNTS = 0xA3
    MERCURY_SET_POS_OVER_SHOOT = 0xA4
    MERCURY_GET_POS_OVER_SHOOT = 0xA5
    SET_BASE_PWM = 0xA5
    SET_BASIC_IO_MODE = 0xA2
    GET_BASIC_IO_MODE = 0xA3

    # Linux GPIO, mode: GPIO.BCM
    SET_GPIO_MODE = 0xAA
    SET_GPIO_UP = 0xAB
    SET_GPIO_OUTPUT = 0xAC
    GET_GPIO_IN = 0xAD

    # set WIFI
    SET_SSID_PWD = 0xB0
    GET_SSID_PWD = 0xB1
    TOOL_SERIAL_RESTORE = 0xB1
    TOOL_SERIAL_READY = 0xB2
    TOOL_SERIAL_AVAILABLE = 0xB3
    TOOL_SERIAL_READ_DATA = 0xB4
    TOOL_SERIAL_WRITE_DATA = 0xB5
    TOOL_SERIAL_FLUSH = 0xB6
    TOOL_SERIAL_PEEK = 0xB7
    TOOL_SERIAL_SET_BAUD = 0xB8
    TOOL_SERIAL_SET_TIME_OUT = 0xB9
    SET_SERVER_PORT = 0xB2
    GET_WIFI_IP_PORT = 0xB3  # myCobot 280 UNO R4 WiFi

    # Get the measured distance
    GET_TOF_DISTANCE = 0xC0
    GET_BASIC_VERSION = 0xC1
    SET_COMMUNICATE_MODE = 0xC2
    GET_COMMUNICATE_MODE = 0xC3
    BASIC_I2C_TRANSACT = 0xC4
    GET_BASIC_MODIFY_VERSION = 0xC5

    # Coordinate transformation
    SET_TOOL_REFERENCE = 0x81
    GET_TOOL_REFERENCE = 0x82
    SET_WORLD_REFERENCE = 0x83
    GET_WORLD_REFERENCE = 0x84
    SET_REFERENCE_FRAME = 0x85
    GET_REFERENCE_FRAME = 0x86
    SET_MOVEMENT_TYPE = 0x87
    GET_MOVEMENT_TYPE = 0x88
    SET_END_TYPE = 0x89
    GET_END_TYPE = 0x8A
    WRITE_MOVE_C = 0x8C
    SOLVE_INV_KINEMATICS = 0x8D
    SET_IDENTIFY_MODE = 0x8E
    GET_IDENTIFY_MODE = 0x8F
    FOURIER_TRAJECTORIES = 0xF8
    GET_DYNAMIC_PARAMETERS = 0x98
    SET_DYNAMIC_PARAMETERS = 0x97
    PARAMETER_IDENTIFY = 0x97
    SOLVE_INV_KINEMATICS = 0x8D

    # Impact checking
    SET_JOINT_CURRENT = 0x90
    GET_JOINT_CURRENT = 0x91
    SET_CURRENT_STATE = 0x92
    PRO450_SET_MOTOR_TYPE = 0x92
    GET_POS_OVER = 0x94
    CLEAR_ENCODERS_ERROR = 0xEA
    GET_DOWN_ENCODERS = 0x96
    WRITE_MOVE_C_R = 0x99

    GET_MOTORS_RUN_ERR = 0x9C

    # planning speed
    GET_PLAN_SPEED = 0xD0
    GET_PLAN_ACCELERATION = 0xD1
    SET_PLAN_SPEED = 0xD2
    SET_PLAN_ACCELERATION = 0xD3
    move_round = 0xD4
    GET_ANGLES_COORDS = 0xD5
    GET_QUICK_INFO = 0xD6
    SET_FOUR_PIECES_ZERO = 0xD7
    MERCURY_SET_TOQUE_GRIPPER = 0xD8
    MERCURY_GET_TOQUE_GRIPPER = 0xD9

    GET_REBOOT_COUNT = 0xD8

    # Motor status read
    GET_SERVO_SPEED = 0xE1
    GET_SERVO_CURRENTS = 0xE2
    GET_SERVO_VOLTAGES = 0xE3
    GET_SERVO_STATUS = 0xE4
    GET_SERVO_TEMPS = 0xE5
    GET_SERVO_LASTPDI = 0xE6
    SERVO_RESTORE = 0xE7
    SET_VOID_COMPENSATE = 0xE7
    SET_TOQUE_GRIPPER = 0xE8
    GET_TOQUE_GRIPPER = 0xE9
    SET_ERROR_DETECT_MODE = 0xE8
    GET_ERROR_DETECT_MODE = 0xE9
    IS_MOTOR_PAUSE = 0xEC
    BACKUP_SERVO_PARAMS = 0xEA
    RESUME_SERVO_PARAMS = 0xEB

    MERCURY_GET_BASE_COORDS = 0xF0
    MERCURY_SET_BASE_COORD = 0xF1
    MERCURY_SET_BASE_COORDS = 0xF2
    MERCURY_JOG_BASE_COORD = 0xF3
    JOG_RPY = 0xF5
    JOG_BASE_RPY = 0xEB

    GET_MONITOR_MODE = 0xFB
    SET_MONITOR_MODE = 0xFC

    MERCURY_DRAG_TECH_SAVE = 0x70
    MERCURY_DRAG_TECH_EXECUTE = 0x71
    MERCURY_DRAG_TECH_PAUSE = 0x72
    MERCURY_DRAG_TEACH_CLEAN = 0x73
    GET_PRO_GRIPPER_OFFSET = 0x47
    SET_PRO_GRIPPER_OFFSET = 0x48

    GET_ROBOT_MODIFIED_VERSION = 1
    GET_ROBOT_FIRMWARE_VERSION = 2
    GET_ROBOT_AUXILIARY_FIRMWARE_VERSION = 3
    GET_ROBOT_ATOM_MODIFIED_VERSION = 4
    GET_ROBOT_TOOL_FIRMWARE_VERSION = 9
    GET_ROBOT_SERIAL_NUMBER = 5
    SET_ROBOT_ERROR_CHECK_STATE = 6
    GET_ROBOT_ERROR_CHECK_STATE = 7
    GET_ROBOT_ERROR_STATUS = 0x15
    GET_ATOM_PRESS_STATUS = 0x6b
    GET_JOINTS_COORD = 0x23
    GET_ROBOT_TOOL_MODIFY_VERSION = 0x04
    GET_ATOM_LED_COLOR = 0x6a
    SET_ATOM_PIN_STATUS = 0x61
    GET_ATOM_PIN_STATUS = 0x62
    SET_MASTER_PIN_STATUS = 0x65
    GET_MASTER_PIN_STATUS = 0x66
    SET_AUXILIARY_PIN_STATUS = 0xa0
    GET_AUXILIARY_PIN_STATUS = 0xa1
    SET_SERVO_MOTOR_CLOCKWISE = 0x73
    GET_SERVO_MOTOR_CLOCKWISE = 0Xea
    CLEAR_ENCODER_ERROR = 0xEA
    SET_SERVO_MOTOR_COUNTER_CLOCKWISE = 0x74
    GET_SERVO_MOTOR_COUNTER_CLOCKWISE = 0xeb
    SET_SERVO_MOTOR_CONFIG = 0x52
    GET_SERVO_MOTOR_CONFIG = 0x53
    CLEAR_RECV_QUEUE = 0x19
    GET_RECV_QUEUE_LENGTH = 0x08
    GET_BASE_COORDS = 0xF0
    BASE_TO_SINGLE_COORDS = 0xF1
    COLLISION = 0xF2
    GET_BASE_COORD = 0xF3
    GET_ALL_BASE_COORDS = 0xF4
    WRITE_BASE_COORD = 0xF5
    WRITE_BASE_COORDS = 0xF6
    JOG_INC_COORD = 0xF7
    COLLISION_SWITCH = 0xF8
    IS_COLLISION_ON = 0xF9
    CLEAR_ROBOT_ERROR = 0x16
    GET_RECV_QUEUE_SIZE = 0x17
    SET_RECV_QUEUE_SIZE = 0x18
    GET_SERVOS_ENCODER_DRAG = 0xEF
    RESTORE_SERVO_SYSTEM_PARAM = 0x0a
    GET_SERVO_D = 0xE8
    SET_SERVO_P = 0x70
    GET_SERVO_P = 0xE7
    # IIC
    # SET_IIC_STATE = 0xA4
    # GET_IIS_BYTE = 0xA5
    # SET_IIC_BYTE = 0xA6
    DRAG_START_RECORD = 0xF1
    DRAG_END_RECORD = 0xF2
    DRAG_GET_RECORD_DATA = 0xF3
    DRAG_GET_RECORD_LEN = 0xF4
    DRAG_CLEAR_RECORD_DATA = 0xF5
    GET_ANGLES_PLAN = 0xF6
    GET_COORDS_PLAN = 0xF7

    SET_COMMUNICATION_MODE = 0x6A
    GET_COMMUNICATION_MODE = 0x6B
    SET_BASE_EXTERNAL_CONFIG = 0x65
    GET_BASE_EXTERNAL_CONFIG = 0x67
    SET_BASE_EXTERNAL_CONTROL = 0x66
    SET_COLOR_PRO450 = 0x0C

    # ultraArm
    END = "\r"
    COORDS_SET = "G0"
    SLEEP_TIME = "G4"
    BACK_ZERO = "G28"
    ABS_CARTESIAN = "G90"
    REL_CARTESIAN = "G91"
    SET_JOINT = "G92"
    SET_PWM = "M21"
    GPIO_CLOSE = "M23"
    GPIO_ON = "M22"
    GRIPPER_ZERO = "M24"
    GIRPPER_OPEN = "M25"
    GIRPPER_RELEASE = "M26"
    FAN_ON = "M27"
    FAN_CLOSE = "M28"
    SET_ANGLE = "M10"
    SET_ANGLES = "M11"
    GET_CURRENT_ANGLE_INFO = "M12"
    SET_JOG_ANGLE = "M13"
    JOG_COORD_ = "M14"
    SET_JOG_STOP = "M15"
    RELEASE_SERVOS = "M17"
    LOCK_SERVOS = "M18"
    GET_CURRENT_COORD_INFO = "M114"
    GET_BACK_ZERO_STATUS = "M119"
    IS_MOVING_END = "M9"
    GET_GRIPPER_ANGLE = "M50"
    SET_SYSTEM_VALUE = "M51"
    GET_SYSTEM_VALUE = "M52"
    GET_SYSTEM_VERSION = "G6"
    GET_MODIFY_VERSION = "G7"
    SET_GRIPPER_ZERO_P340 = "M24"
    SET_GRIPPER_ANGLE_P340 = "M25"
    SET_GRIPPER_RELEASE_P340 = "M26"
    SET_GRIPPER_CLOSE_POSITION_P340 = "M29"
    GET_GRIPPER_POSITION_P340 = "M30"
    CALIBRATE_JOINT_P340 = "M31"
    GET_CALIBRATE_STEP_P340 = "M32"
    GET_GRIPPER_ANGLE_P340 = "M50"

    # ultraArm P1
    SET_COORDS = 'G1'
    COLLISION_UNLOCK = 'M5'
    MOVE_PAUSE_P1 = 'M6'
    MOVE_RESUME_P1 = 'M7'
    GET_JOINT_ACC_P1 = 'M8'
    SET_JOINT_ACC_P1 = 'M9'
    GET_MOVE_PAUSE_STATUS_P1 = 'M10'
    SET_ANGLES_P1 = 'G1'
    SET_ANGLE_P1 = 'G1'
    GET_JOINT_ANGLES_COORDS = 'M12'
    # GET_JOINT_ANGLES_COORDS = '?'
    SET_JOG_ANGLE_P1 = 'M13'
    SET_JOG_COORD_P1 = 'M14'
    SET_STOP_P1 = 'M15'
    SET_JOINT_DISABLE = 'M17'
    SET_JOINT_ENABLE = 'M18'
    JOG_INCREMENT_ANGLE_P1 = 'M19'
    JOG_INCREMENT_COORD_P1 = 'M20'
    SET_JOINT_ZERO_CALIBRATION_P1 = 'M30'
    SET_J1_ENCODER_CALIBRATION_P1 = 'M31'
    SET_J1_ENCODER_CURRENT_CALIBRATION_P1 = 'M33'
    GET_J1_ENCODER_CALIBRATION_STATUS = 'M34'
    GET_GRIPPER_ANGLE_P1 = 'M50'
    SET_GRIPPER_ANGLE_P1 = 'M25'
    SET_GRIPPER_PARAMETER_P1 = 'M24'
    GET_GRIPPER_PARAMETER_P1 = 'M26'
    GET_GRIPPER_RUN_STATUS_P1 = 'M27'
    SET_GRIPPER_ENABLE_STATUS_P1 = 'M28'
    SET_GRIPPER_ZERO_P1 = 'M29'
    SET_BASIC_OUTPUT_P1 = 'M60'
    GET_BASE_IO_STATE_P1 = 'M61'
    SET_DIGITAL_OUTPUT_P1 = 'M62'
    GET_END_IO_STATE_P1 = 'M63'
    SET_PUMP_STATE_P1 = 'M70'
    SET_PWM_LASER_MODE = 'M80'
    SET_PWM_LASER = 'M81'
    SET_PWM_CUSTOM_MODE = 'M82'
    SET_PWM_CUSTOM = 'M83'
    UPDATE_ENCODER_DATA_P1 = 'M92'
    GET_BACK_ZERO_STATUS_P1 = "M119"
    GET_RUNNING_STATUS_P1 = "M200"
    SET_I2C_P1 = "M300"
    GET_SYSTEM_VERSION_P1 = "G6"
    GET_MODIFY_VERSION_P1 = "G7"
    GET_ERROR_INFO_P1 = "G8"
    SET_REBOOT = 'G10'
    UPGRADE_RESTART = 'G11'
    GET_MOTOR_ENABLE_STATUS = 'M22'
    CLEAR_ZERO_CALIBRATION_STATUS = 'M32'
    SET_STATUS_LIGHTS_COLOR = 'M33'
    SET_BUTTON_ENABLE = 'M35'
    SET_BUTTON_DISABLE = 'M36'
    FORCED_RESET_ZERO = 'M37'
    CONVEYOR_BELT_CONTROL = 'M38'
    CONVEYOR_BELT_STOP = 'M39'
    SET_RGB_COLOR = 'M23'
    SET_PREVIEW_MODE = 'M51'
    CLEAR_ERROR_STATUS = 'M40'
    GET_END_BUTTON_STATUS = 'M64'
    SET_COORD_INVERSE_SOLUTION = 'M46'
    SET_ANGLE_CORRECT_SOLUTION = 'M47'
    SET_COLLISION_THRESHOLD_P1 = 'M21'
    GET_COLLISION_THRESHOLD_P1 = 'M3'
    GET_PWM_STATUS_P1 = 'M84'
    GET_LIMIT_SWITCH_STATE_P1 = 'M52'
    LASER_ENGRAVING_PAUSE_TIME = 'G4'

    # ultraArm P1 Screen
    GET_SYSTEM_SCREEN_VERSION_P1 = "M401"
    GET_MODIFY_SCREEN_VERSION_P1 = "M402"
    SET_COMMUNICATION_BAUD_RATE_P1 = "M403"
    GET_ANGLES_P1 = "M405"
    GET_COORDS_P1 = "M406"
    DRAG_TEACH_START_P1 = "M410"
    DRAG_TEACH_SAVE_P1 = "M411"
    DRAG_TEACH_EXECUTE_P1 = "M412"
    DRAG_TEACH_PAUSE_P1 = "M413"
    DRAG_TEACH_RESUME_P1 = "M414"
    DRAG_TEACH_STOP_P1 = "M415"
    RECEIVE_485_DATA_P1 = "M420"
    WIFI_OPEN_P1 = "M430"
    SET_WIFI_PASSWORD = "M431"
    CHECK_SD_CARD = "M440"
    GET_SD_CARD_MEMORY = "M441"
    START_DOWNLOAD_FIRMWARE = "M450"
    FINISH_DOWNLOAD_FIRMWARE = "M451"
    GET_QUEUE_SIZE_P1 = "M600"
    SET_MODBUS_MODE_P1 = "M603"
    SET_SN_CODE = 'M604'
    GET_SN_CODE = 'M605'
    SET_ROBOT_ID_P1 = 'M606'
    GET_ROBOT_ID_P1 = 'M607'
    GET_WIFI_IP_PORT_P1 = 'M608'
    GET_BLUETOOTH_MAC_P1 = 'M609'
    GET_WIFI_SIGNAL_P1 = 'M613'
    GET_BLUETOOTH_SIGNAL_P1 = 'M614'
    SET_SPI_LOG_MODE = 'M610'
    GET_COMMUNICATION_MODE_P1 = 'M612'
    SET_UART1_COMMUNICATION_MODE = 'M615'
    GET_DEFAULT_SENSOR_INITIALIZE_P1 = 'M110'




    # MyArm M750
    IS_SD_INSERT = 0xC4


class MyagvPlusCommand(object):
    """MyAGV Plus ESP32 Serial Protocol Command Codes"""
    GET_MODIFY_VERSION = 0x01
    GET_SYSTEM_VERSION = 0x02
    SET_DEBUG_STATE = 0x03
    GET_DEBUG_STATE = 0x04
    GET_ROBOT_STATUS = 0x05
    POWER_CONTROL = 0x10
    IS_POWER_ON = 0x12
    GET_ALL_MSG = 0x14
    SET_AUTO_REPORT_STATE = 0x23
    GET_AUTO_REPORT_STATE = 0x24
    SET_COMMUNICATION_STATE = 0x32
    GET_COMMUNICATION_STATE = 0x33
    SET_LED_COLOR = 0x34
    SET_LED_MODE = 0x3A
    SET_PIN_OUTPUT = 0x40
    GET_PIN_INPUT = 0x41
    SET_FAN_STATE = 0x42
    SET_PUMP_STATE = 0x43
    SET_PUMP_IO = 0x44


class DataProcessor(object):
    crc_robot_class = ["Mercury", "MercurySocket", "Pro630", "Pro630Client", "Pro400Client", "Pro400", "MercuryTest", "Pro450Client"]

    def __init__(self, debug=False):
        """
        Args:
            debug    : whether show debug info
        """
        self._version = sys.version_info[:2][0]
        self.debug = debug
        setup_logging(self.debug)
        self.log = logging.getLogger(__name__)
        self.calibration_parameters = calibration_parameters

    def _mesg(self, genre, *args, **kwargs):
        """
        Args:
            genre: command type (Command)
            *args: other data.
                   It is converted to octal by default.
                   If the data needs to be encapsulated into hexadecimal,
                   the array is used to include them. (Data cannot be nested)
            **kwargs: support `has_reply`
                has_reply: Whether there is a return value to accept.
        """
        command_data = self._process_data_command(genre, self.__class__.__name__, args)
        if genre == 178:
            # 修改wifi端口
            command_data = self._encode_int16(command_data)

        elif genre in [76, 77]:
            command_data = [command_data[0]] + self._encode_int16(command_data[1] * 10)
        elif genre == 115 and self.__class__.__name__ not in self.crc_robot_class and self.__class__.__name__ not in ['MyArmC', 'MyArmM']:
            command_data = [command_data[1], command_data[3]]
        LEN = len(command_data) + 2

        command = [
            ProtocolCode.HEADER,
            ProtocolCode.HEADER,
            LEN,
            genre,
        ]
        if command_data:
            command.extend(command_data)
        if self.__class__.__name__ in self.crc_robot_class:
            command[2] += 1
            command.extend(self.crc_check(command))
        else:
            command.append(ProtocolCode.FOOTER)
        real_command = self._flatten(command)
        has_reply = kwargs.get("has_reply", False)
        _async = kwargs.get("_async", False)
        return real_command, has_reply, _async

    # Functional approach
    def _encode_int8(self, data):
        return struct.pack("b", data)

    @classmethod
    def _encode_int16(cls, data):
        if isinstance(data, int):
            return [
                ord(i) if isinstance(i, str) else i
                for i in list(struct.pack(">h", data))
            ]
        else:
            res = []
            for v in data:
                t = cls._encode_int16(v)
                res.extend(t)
        return res

    def _decode_int8(self, data):
        return struct.unpack("B", data)[0]

    def _decode_int16(self, data):
        return struct.unpack(">h", data)[0]

    def _angle3int(self, angle):
        return int(angle * 1000)

    def _angle2int(self, angle):
        return int(angle * 100)

    def _coord2int(self, coord):
        return int(coord * 10)

    def _int2angle(self, _int):
        return round(_int / 100.0, 3)

    def _int3angle(self, _int):
        return round(_int / 1000, 3)

    def _int2coord(self, _int):
        return round(_int / 10.0, 2)

    @classmethod
    def crc_check(cls, command):
        crc = 0xffff
        for index in range(len(command)):
            crc ^= command[index]
            for _ in range(8):
                if crc & 1 == 1:
                    crc >>= 1
                    crc ^= 0xA001
                else:
                    crc >>= 1
        if crc > 0x7FFF:
            crc_res = list(struct.pack(">H", crc))
        else:
            crc_res = cls._encode_int16(crc)
        for i in range(2):
            if isinstance(crc_res[i], str):
                crc_res[i] = ord(crc_res[i])
        return crc_res

    # def encode_int16(self, data):
    #     encoded_data = []

    #     if isinstance(data, int):
    #         encoded_data.extend(struct.pack(">h", data))
    #     else:
    #         for elem in data:
    #             encoded_data.extend(struct.pack(">h", elem))

    #     return [byte for byte in encoded_data]

    def _flatten(self, lst):
        flat_list = []
        for item in lst:
            if not isinstance(item, list):
                flat_list.append(item)
            else:
                flat_list.extend(self._flatten(item))
        return flat_list

    def _process_data_command(self, genre, _class, args):
        if not args:
            return []

        processed_args = []
        for index in range(len(args)):
            if isinstance(args[index], list):
                if genre in [ProtocolCode.SET_ENCODERS_DRAG, ProtocolCode.SET_DYNAMIC_PARAMETERS] and index in [0,1] and _class in self.crc_robot_class:
                    for data in args[index]:
                        byte_value = int(data).to_bytes(4, byteorder='big', signed=True)
                        res = []
                        for i in range(len(byte_value)):
                            res.append(byte_value[i])
                        processed_args.extend(res)
                else:
                    if _class in self.crc_robot_class and genre == ProtocolCode.TOOL_SERIAL_WRITE_DATA:
                        processed_args.extend(args[index])
                    else:
                        processed_args.extend(self._encode_int16(args[index]))
            else:
                if isinstance(args[index], str):
                    processed_args.append(args[index])
                else:
                    if genre == ProtocolCode.SET_SERVO_DATA and _class in self.crc_robot_class and index == 2:
                        byte_value = args[index].to_bytes(2, byteorder='big', signed=True)
                        res = []
                        for i in range(len(byte_value)):
                            res.append(byte_value[i])
                        processed_args.extend(res)
                    else:
                        processed_args.append(args[index])

        return processed_args

    def _is_frame_header(self, data, pos1, pos2):
        return data[pos1] == ProtocolCode.HEADER and data[pos2] == ProtocolCode.HEADER

    def _process_received(self, data, genre, arm=6):
        if not data:
            return None
        if self.__class__.__name__ in ("MyCobot280", "MyCobot280Socket") and not getattr(self, "unoq_bridge", False):
            if genre == ProtocolCode.SET_SSID_PWD:
                return 1 if data == bytes([0xFE, 0xFE, 2, genre, 0xFA]) else -1
            if genre == ProtocolCode.SET_SERVER_PORT:
                return 1 if data == bytes([0xFE, 0xFE, 3, genre, 1, 0xFA]) else -1
            if genre == ProtocolCode.GET_WIFI_IP_PORT:
                fields = data.split()
                if len(fields) != 4 or fields[0] != b'ip:' or fields[2] != b'port:' or not fields[3].isdigit():
                    return -1
                try:
                    ip = str(IPv4Address(fields[1].decode("ascii")))
                    port = int(fields[3])
                except ValueError:
                    return -1
                return (ip, port) if 1 <= port <= 32767 else -1
            if genre == ProtocolCode.GET_SSID_PWD:
                account, sep, password = data.rstrip(b'\r\n').partition(b' password: ')
                if not sep or not account.startswith(b'ssid: ') or len(account[6:]) > 32 or len(password) > 64:
                    return -1
                try:
                    return account[6:].decode(), password.decode()
                except UnicodeDecodeError:
                    return -1
        if genre == 177:
            data = data.decode("utf-8").split(" ")
            return data[1], data[-1]
        elif data == b'\xfe\xfe\x04[\x01\r\x87':
            # 水星到位反馈
            return 1
        data = bytearray(data)
        data_len = len(data)
        # Get valid header: 0xfe0xfe
        header_i, header_j = 0, 1
        while header_j < data_len - 4:
            if self._is_frame_header(data, header_i, header_j):
                if arm in [6, 7, 14, 8]:
                    cmd_id = data[header_i + 3]
                elif arm == 12:
                    cmd_id = data[header_i + 4]
                # compare send header and received header
                if cmd_id == genre:
                    break
            header_i += 1
            header_j += 1
        else:
            return None
        if arm in [6, 7, 8]:
            data_len = data[header_i + 2] - 2
        elif arm == 12:
            data_len = data[header_i + 3] - 2
        elif arm == 14:
            data_len = data[header_i + 2] - 3
        # unique_data = [ProtocolCode.GET_BASIC_INPUT, ProtocolCode.GET_DIGITAL_INPUT, ProtocolCode.SET_BASIC_OUTPUT]
        unique_data = [ProtocolCode.GET_BASIC_INPUT, ProtocolCode.GET_DIGITAL_INPUT]
        if cmd_id == ProtocolCode.GET_DIGITAL_INPUT and arm == 14:
            data_pos = header_i + 4
        elif cmd_id in unique_data:
            if arm == 12:
                data_pos = header_i + 6
            else:
                data_pos = header_i + 5
            data_len -= 1
        else:
            if arm in [6, 7, 14, 8]:
                data_pos = header_i + 4
            elif arm == 12:
                data_pos = header_i + 5
        valid_data = data[data_pos: data_pos + data_len]
        # process valid data
        res = []
        # if genre in [ProtocolCode.GET_SERVO_VOLTAGES, ProtocolCode.GET_SERVO_TEMPS, ProtocolCode.GO_ZERO]:
        if genre in [ProtocolCode.GET_SERVO_VOLTAGES, ProtocolCode.GET_SERVO_TEMPS]:
            for i in valid_data:
                res.append(i)
            return res

        if data_len in [6, 8, 12, 14, 16, 24, 26, 60]:
            ignor_t = (
                ProtocolCode.GET_SERVO_CURRENTS,
                ProtocolCode.GET_SERVO_TEMPS,
                ProtocolCode.GET_SERVO_VOLTAGES,
                # ProtocolCode.GET_SERVO_STATUS,
                ProtocolCode.IS_ALL_SERVO_ENABLE
            )
            if data_len == 8 and (
                    (arm == 14 and cmd_id == ProtocolCode.IS_INIT_CALIBRATION) or
                    (arm == 8 and cmd_id in ignor_t)
            ) or data_len == 6 and cmd_id in ignor_t:
                for v in valid_data:
                    res.append(v)
                return res
            elif data_len == 8 and arm == 14 and cmd_id == ProtocolCode.GET_DOWN_ENCODERS:
                i = 0
                while i < data_len:
                    byte_value = int.from_bytes(valid_data[i:i + 4], byteorder='big', signed=True)
                    i += 4
                    res.append(byte_value)
                return res
            for header_i in range(0, len(valid_data), 2):
                one = valid_data[header_i: header_i + 2]
                res.append(self._decode_int16(one))
            if genre in [ProtocolCode.GET_SERVO_STATUS]:
                res.clear()
                for i in valid_data:
                    res.append(i)
            error_key = None
            if genre == ProtocolCode.GET_ROBOT_STATUS:
                error_key = "robot_error"
            if genre == ProtocolCode.GET_SERVO_STATUS:
                error_key = "servo_error"
            if error_key is not None:
                robot_320_info = Robot320Info.error_info
                locale_lang = get_local_language()
                # for i in range(len(res)):
                #     if res[i] != 0:
                #         data_bin = bin(res[i])[2:]
                #         error_list = []
                #         data_bin_len = len(data_bin)
                #         for j in range(data_bin_len):
                #             if data_bin[data_bin_len - 1 - j] != 0:
                #                 error_list.append(j)
                #                 if locale_lang == "zh_CN":
                #                     print("错误: 关节{} - {}".format(i + 1, robot_320_info[locale_lang][error_key].get(j, 255)))
                #                 else:
                #                     print("Error: Joint{} - {}".format(i + 1, robot_320_info[locale_lang][error_key].get(j, 255)))
                #         res[i] = error_list
                for i in range(len(res)):
                    val = res[i]
                    error_list = []
                    if val != 0:
                        for bit in range(16):
                            if (val >> bit) & 1:
                                error_list.append(bit)
                                if locale_lang == "zh_CN":
                                    print("错误: 关节{} - {}".format(i + 1, robot_320_info[locale_lang][error_key].get(bit, "未知错误")))
                                else:
                                    print("Error: Joint{} - {}".format(i + 1, robot_320_info[locale_lang][error_key].get(bit, "Unknown error")))
                    res[i] = error_list if error_list else 0
        elif data_len == 2:
            if genre in [
                ProtocolCode.GET_PLAN_SPEED,
                ProtocolCode.GET_PLAN_ACCELERATION,
            ]:
                return [
                    self._decode_int8(valid_data[0:1]),
                    self._decode_int8(valid_data[1:]),
                ]
            elif genre in [ProtocolCode.IS_SERVO_ENABLE]:
                return [self._decode_int8(valid_data[1:2])]
            elif genre in [ProtocolCode.GET_ERROR_INFO, ProtocolCode.GET_MASTER_PIN_STATUS]:
                return [self._decode_int8(valid_data[1:])]
            res.append(self._decode_int16(valid_data))
        elif data_len == 3:
            if genre == ProtocolCode.GET_ATOM_PRESS_STATUS:
                return [data for data in valid_data]
            res.append(self._decode_int16(valid_data[1:]))
        elif data_len == 4:
            if genre == ProtocolCode.COBOTX_GET_ANGLE and arm == 14:
                byte_value = int.from_bytes(valid_data, byteorder='big', signed=True)
                res.append(byte_value)
                return res
            for i in range(1, 4):
                res.append(valid_data[i])
        elif data_len == 7:
            error_list = [i for i in valid_data]
            for i in error_list:
                if i in range(16, 23):
                    res.append(1)
                elif i in range(23, 29):
                    res.append(2)
                elif i in range(32, 112):
                    res.append(3)
                else:
                    res.append(i)
            error_key = None
            if genre == ProtocolCode.READ_NEXT_ERROR:
                error_key = "read_next_error"
            if error_key is not None:
                robot_320_info = Robot320Info.error_info
                locale_lang = get_local_language()
                for i in range(len(res)):
                    val = res[i]
                    error_list = []
                    if val != 0:
                        for bit in range(8):
                            if (val >> bit) & 1:
                                error_list.append(bit)
                                if locale_lang == "zh_CN":
                                    print("错误: 关节{} - {}".format(i + 1,
                                                                     robot_320_info[locale_lang][error_key].get(bit, "未知错误")))
                                else:
                                    print("Error: Joint{} - {}".format(i + 1,
                                                                       robot_320_info[locale_lang][error_key].get(bit, "Unknown error")))
                    res[i] = error_list if error_list else 0

        elif data_len == 28:
            if genre == ProtocolCode.GET_QUICK_INFO:
                for header_i in range(0, len(valid_data) - 2, 2):
                    one = valid_data[header_i: header_i + 2]
                    res.append(self._decode_int16(one))
                res.append(valid_data[-2])
                res.append(valid_data[-1])
            else:
                for i in range(0, data_len, 4):
                    byte_value = int.from_bytes(valid_data[i:i + 4], byteorder='big', signed=True)
                    res.append(byte_value)
        elif data_len == 40:
            i = 0
            while i < data_len:
                if i < 28:
                    byte_value = int.from_bytes(valid_data[i:i + 4], byteorder='big', signed=True)
                    res.append(byte_value)
                    i += 4
                else:
                    one = valid_data[i: i + 2]
                    res.append(self._decode_int16(one))
                    i += 2
        elif data_len == 30:
            i = 0
            res = []
            while i < 30:
                if i < 9 or i >= 23:
                    res.append(valid_data[i])
                    i += 1
                elif i < 23:
                    one = valid_data[i: i + 2]
                    res.append(self._decode_int16(one))
                    i += 2
            return res
        elif data_len == 32:
            def byte2int(bvs):
                return list(map(lambda _i: self._decode_int16(bvs[_i:_i + 2]), range(0, 16, 2)))

            return [byte2int(valid_data[0:16]), byte2int(valid_data[16:32])]

        elif data_len == 48:
            if genre == ProtocolCode.GET_QUICK_INFO:
                i = 0
                while i < data_len:
                    if i < 28:
                        byte_value = int.from_bytes(valid_data[i:i + 4], byteorder='big', signed=True)
                        res.append(byte_value)
                        i += 4
                    elif i < 40:
                        one = valid_data[i: i + 2]
                        res.append(self._decode_int16(one))
                        i += 2
                    else:
                        res.append(valid_data[i])
                        i += 1
        elif data_len == 38:
            i = 0
            res = []
            while i < data_len:
                if i < 10 or i >= 30:
                    res.append(valid_data[i])
                    i += 1
                elif i < 38:
                    one = valid_data[i: i + 2]
                    res.append(self._decode_int16(one))
                    i += 2
            return res
        else:
            if genre in [
                ProtocolCode.GET_SERVO_VOLTAGES,
                ProtocolCode.GET_SERVO_STATUS,
                ProtocolCode.GET_SERVO_TEMPS,
                ProtocolCode.GET_TOQUE_GRIPPER,
            ]:
                for i in range(data_len):
                    data1 = self._decode_int8(valid_data[i: i + 1])
                    res.append(0xFF & data1 if data1 < 0 else data1)
                return res
            res.append(self._decode_int8(valid_data))
        if genre == ProtocolCode.GET_ACCEI_DATA:
            for i in range(len(res)):
                res[i] /= 1000
        return res

    def _process_single(self, data):
        return data[0] if data else -1

    def _parse_high_low_bytes(self, data):
        if not data or len(data) % 2 != 0:
            return []

        result = []
        for i in range(0, len(data), 2):
            high = data[i]
            low = data[i + 1]
            value = (high << 8) | low
            result.append(value)
        return result

    def _process_high_low_bytes(self, data):
        if not data:
            return -1

        if len(data) < 2:
            return -1
        if 3 < len(data) - 2:
            result = []
            for i in range(3, len(data) - 1, 2):
                combined_value = (data[i] << 8) | data[i + 1]
                result.append(combined_value)
            return result
        else:
            # Get the last two bits, low and high
            low_byte = data[-1]
            high_byte = data[-2]
            combined_value = (high_byte << 8) | low_byte
            if len(data) > 2 and data[2] in [MyHandGripper.GET_HAND_MAJOR_FIRMWARE_VERSION]:
                combined_value = combined_value / 10
            return combined_value

    def _parse_bytes_to_int(self, data):
        """将多个字节组合为一个整数（大端）"""
        value = 0
        for byte in data:
            value = (value << 8) | byte
        return value

    def _split_joint_and_speed(self, data):
        if all(x == 0 for x in data):
            return -1
        joints = data[::2]  # 偶数索引：关节角度
        speeds = data[1::2]  # 奇数索引：对应速度
        return [joints, speeds]

    @staticmethod
    def check_python_version():
        if sys.version_info.major == 2:
            return 2
        elif sys.version_info.major == 3:
            return 3
        else:
            return -1


def _format_debug_bytes(data):
    command_log = ""
    for d in data:
        if isinstance(d, str):
            d = ord(d)
        command_log += "{:02X} ".format(d)
    return command_log


def parse_basic_io_reply(real_command, data, genre):
    """Parse A0-A3 replies into [pin_no, value]."""
    if not data or len(data) != 7 or data[2] != 0x04:
        return -1
    if (
        data[0] != ProtocolCode.HEADER
        or data[1] != ProtocolCode.HEADER
        or data[3] != genre
        or data[-1] != ProtocolCode.FOOTER
    ):
        return -1

    request_pin = real_command[4]
    reply_pin = data[4]
    reply_value = data[5]
    if reply_pin != request_pin:
        return -1
    if genre in (ProtocolCode.SET_BASIC_OUTPUT, ProtocolCode.SET_BASIC_IO_MODE):
        if reply_value != real_command[5]:
            return -1
    return [reply_pin, reply_value]


def parse_i2c_reply(real_command, data):
    """Return read data or an error code, write status or [0, error_code], or -1 for invalid replies."""
    if not data or len(data) < 6:
        return -1
    if (
        data[0] != ProtocolCode.HEADER
        or data[1] != ProtocolCode.HEADER
        or data[2] != len(data) - 3
        or data[3] != ProtocolCode.BASIC_I2C_TRANSACT
        or data[-1] != ProtocolCode.FOOTER
    ):
        return -1

    request_rw = real_command[4]
    status = data[4]
    if status == 0x00:
        if len(data) != 7 or data[5] not in (0x01, 0x02, 0x03):
            return -1
        if request_rw == 0x01:
            return [status, data[5]]
        return data[5]
    if status != 0x01:
        return -1

    if request_rw == 0x01:
        if len(data) != 6:
            return -1
        return 1

    request_len = real_command[8]
    payload = list(data[5:-1])
    if len(payload) != request_len:
        return -1
    return payload


def write(self, command, method=None):
    if len(command) > 5 and command[3] == ProtocolCode.SET_SSID_PWD:
        command = "'" + command[4] + "'" + "(" + command[5] + ")"
        command = command.encode()
    if method == "socket":
        log_command = ""
        for i in command:
            if isinstance(i, str):
                log_command += i
            else:
                # log_command += hex(i)[2:] + " "
                log_command += f"{i:02X} "
        self.log.debug("_write: {}".format(log_command))

        py_version = DataProcessor.check_python_version()
        if py_version == 2:
            # 检查套接字是否有效
            if not self.sock or self.sock.fileno() == -1:
                return

            try:
                self.sock.sendall("".join([chr(b) for b in command]))
            except OSError as e:
                raise e
        else:
            if isinstance(command, str):
                command = command.encode()
            else:
                command = bytes(command)
            if not self.sock or self.sock.fileno() == -1:
                return

            try:
                self.sock.sendall(command)
            except OSError as e:
                self.log.error(f"Socket send error: {e}")
                raise

    else:
        # self._serial_port.reset_input_buffer()
        self.log.debug("_write: {}".format(_format_debug_bytes(command)))
        try:
            # 检查串口是否打开
            if not self._serial_port.isOpen():
                return

            self._serial_port.write(command)
        except serial.SerialException as e:
            self.log.error(f"Serial port error: {e}")
            raise

        # self._serial_port.write(command)
        # self._serial_port.flush()


def read(self, genre, method=None, command=None, _class=None, timeout=None, real_command=None):
    datas = b""
    data_len = -1
    k = 0
    pre = 0
    t = time.time()
    if platform.system() == "Windows":
        wait_time = 0.15
    else:
        wait_time = 0.5
    if method is not None:
        wait_time = 0.3
    if timeout is not None:
        wait_time = timeout
    if _class in DataProcessor.crc_robot_class:
        if genre == ProtocolCode.POWER_ON:
            wait_time = 8
        elif genre in [ProtocolCode.POWER_OFF, ProtocolCode.RELEASE_ALL_SERVOS, ProtocolCode.FOCUS_ALL_SERVOS,
                       ProtocolCode.RELEASE_SERVO, ProtocolCode.FOCUS_SERVO, ProtocolCode.STOP]:
            wait_time = 3
        elif genre in [ProtocolCode.SEND_ANGLE, ProtocolCode.SEND_ANGLES, ProtocolCode.SEND_COORD,
                       ProtocolCode.SEND_COORDS, ProtocolCode.JOG_ANGLE, ProtocolCode.JOG_COORD,
                       ProtocolCode.JOG_INCREMENT, ProtocolCode.JOG_INCREMENT_COORD,
                       ProtocolCode.COBOTX_SET_SOLUTION_ANGLES]:
            wait_time = 300
    elif _class in ["MyCobot", "MyCobotSocket", "MyCobot320", "MyCobot320Socket"]:
        if genre == ProtocolCode.GET_ROBOT_STATUS:
            wait_time = 75
    elif genre == ProtocolCode.GET_ROBOT_STATUS:
        wait_time = 90
    elif genre == ProtocolCode.SET_SSID_PWD or genre == ProtocolCode.GET_SSID_PWD:
        wait_time = 0.05
    elif genre in [ProtocolCode.INIT_ELECTRIC_GRIPPER, ProtocolCode.SET_GRIPPER_MODE]:
        wait_time = 0.3
    elif genre in [ProtocolCode.SET_GRIPPER_CALIBRATION]:
        wait_time = 0.4
    if real_command:
        if genre == ProtocolCode.SET_TOQUE_GRIPPER:
            if real_command[6] in [MyHandGripper.SET_HAND_GRIPPER_CALIBRATION, MyHandGripper.SET_HAND_GRIPPER_ANGLES,
                                   MyHandGripper.SET_HAND_GRIPPER_PINCH_ACTION_SPEED_CONSORT,
                                   ProGripper.SET_GRIPPER_CALIBRATION, ProGripper.SET_GRIPPER_ABS_ANGLE]:
                wait_time = 10
            else:
                wait_time = 0.2
        elif genre == ProtocolCode.GET_TOQUE_GRIPPER:
            wait_time = 0.2

    data = b""
    # Other models use 0xB3 for binary tool serial replies.
    text_reply = genre == ProtocolCode.GET_SSID_PWD or (
        genre == ProtocolCode.GET_WIFI_IP_PORT and self.__class__.__name__ in ("MyCobot280", "MyCobot280Socket")
    )
    if method is not None:
        if real_command:
            if genre == ProtocolCode.SET_TOQUE_GRIPPER:
                if real_command[6] in [MyHandGripper.SET_HAND_GRIPPER_CALIBRATION,
                                       MyHandGripper.SET_HAND_GRIPPER_ANGLES,
                                       MyHandGripper.SET_HAND_GRIPPER_PINCH_ACTION_SPEED_CONSORT,
                                       ProGripper.SET_GRIPPER_CALIBRATION, ProGripper.SET_GRIPPER_ABS_ANGLE]:
                    wait_time = 10
                else:
                    wait_time = 0.3
        try:
            self.sock.settimeout(wait_time)
            if text_reply:
                # WiFi text replies may span multiple packets.
                deadline = time.monotonic() + (timeout if timeout is not None else 1.0)
                try:
                    while len(data) < 128 and not data.endswith(b'\n'):
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            break
                        if data and self.__class__.__name__ == "MyCobot280Socket":
                            remaining = min(remaining, 0.1)
                        self.sock.settimeout(remaining)
                        try:
                            chunk = self.sock.recv(128 - len(data))
                        except socket.timeout:
                            break
                        if not chunk:
                            break
                        data += chunk
                finally:
                    self.sock.settimeout(timeout if timeout is not None else wait_time)
            elif genre == 192:
                while True:
                    data += self.sock.recv(1024)
                    if len(data) == 6:
                        break
            else:
                data = self.sock.recv(1024)
                if self.__class__.__name__ == "MyCobot280Socket" and genre in (
                        ProtocolCode.SET_SSID_PWD, ProtocolCode.SET_SERVER_PORT):
                    while data and (len(data) < 3 or len(data) < data[2] + 3):
                        chunk = self.sock.recv(1024)
                        if not chunk:
                            break
                        data += chunk
                if self.__class__.__name__ == "MyCobot280Socket" and genre in (
                        ProtocolCode.SET_BASIC_OUTPUT, ProtocolCode.GET_BASIC_INPUT,
                        ProtocolCode.SET_BASIC_IO_MODE, ProtocolCode.GET_BASIC_IO_MODE):
                    while data and len(data) < 7:
                        chunk = self.sock.recv(7 - len(data))
                        if not chunk:
                            break
                        data += chunk
                if isinstance(data, str):
                    datas = bytearray()
                    for i in data:
                        datas += hex(ord(i))
        except:
            data = b""
        self.log.debug("_read : {}".format(_format_debug_bytes(data)))
        return data
    else:
        if text_reply:
            deadline = time.monotonic() + (timeout if timeout is not None else 1.0)
            idle_until = time.monotonic() + 0.1
            while len(datas) < 128 and time.monotonic() < deadline:
                waiting = getattr(self._serial_port, "in_waiting", None)
                if waiting is None:
                    waiting = self._serial_port.inWaiting()
                if not waiting:
                    if time.monotonic() >= idle_until:
                        break
                    time.sleep(0.005)
                    continue
                chunk = self._serial_port.read(min(waiting, 128 - len(datas)))
                if not chunk:
                    break
                datas += chunk
                if datas.endswith(b'\n'):
                    break
                idle_until = time.monotonic() + 0.1
            self.log.debug("_read : {}".format(_format_debug_bytes(datas)))
            return datas
        elif genre == ProtocolCode.GET_ACCEI_DATA:
            wait_time = 1
        max_data_len = 30
        if genre == ProtocolCode.BASIC_I2C_TRANSACT and self.__class__.__name__ in ("MyCobot280", "MechArm270"):
            # C4 read replies include the command, status and footer in LEN.
            max_data_len = MAX_BASIC_I2C_DATA_LEN + 3
        while True and time.time() - t < wait_time:
            data = self._serial_port.read()
            if not data:
                continue
            # self.log.debug("data: {}".format(data))
            k += 1
            if _class in DataProcessor.crc_robot_class:
                if data_len == 3:
                    datas += data
                    crc = self._serial_port.read(2)
                    if DataProcessor.crc_check(datas) == [v for v in crc]:
                        datas += crc
                        break
            if data_len == 1 and data == b"\xfa":
                datas += data
                if [i for i in datas] == command:
                    if genre in (
                            ProtocolCode.GET_ATOM_PRESS_STATUS,
                            ProtocolCode.GET_SERVO_MOTOR_COUNTER_CLOCKWISE,
                            ProtocolCode.GET_SERVO_MOTOR_CLOCKWISE,
                            ProtocolCode.GET_SERVO_P,
                    ) and _class in ["MyArmM", "MyArmC", "MyArmAPI"]:
                        break
                    datas = b''
                    data_len = -1
                    k = 0
                    pre = 0
                    continue
                break
            elif len(datas) == 2:
                data_len = struct.unpack("b", data)[0]
                if data_len < 0 or data_len > max_data_len:
                    data_len = -1
                    continue
                datas += data
            elif len(datas) > 2 and data_len > 0:
                datas += data
                data_len -= 1
            elif data == b"\xfe":
                if datas == b"":
                    datas += data
                    pre = k
                else:
                    if k - 1 == pre:
                        datas += data
                    else:
                        datas = b"\xfe"
                        pre = k
        else:
            datas = b''
        self.log.debug("_read : {}".format(_format_debug_bytes(datas)))

        return datas
