# coding=utf-8

from __future__ import division
import time
import math
import logging
import threading

from pymycobot.log import setup_logging
from pymycobot.generate import CommandGenerator
from pymycobot.common import ProtocolCode, write, read, parse_basic_io_reply, parse_i2c_reply
from pymycobot.error import calibration_parameters


class MyCobot280(CommandGenerator):
    """MyCobot280 Python API Serial communication class.

    Supported methods:

        # Overall status
            set_free_mode()
            is_free_mode()
            get_error_information()
            clear_error_information()
            set_fresh_mode()
            get_fresh_mode()
            read_next_error()
            Other at parent class: `CommandGenerator`.

        # MDI mode and operation
            get_radians()
            send_radians()
            sync_send_angles() *
            sync_send_coords() *
            get_angles_coords()
            Other look at parent class: `CommandGenerator`.

        # JOG mode and operation
            jog_rpy()
            set_HTS_gripper_torque()
            get_HTS_gripper_torque()
            get_gripper_protect_current()
            init_gripper()
            set_gripper_protect_current()
            Other at parent class: `CommandGenerator`.

        # Running status and Settings
            set_joint_max()
            set_joint_min()
            Look at parent class: `CommandGenerator`.

        # Servo control
            move_round()
            set_four_pieces_zero()
            Other at parent class: `CommandGenerator`.

        # Atom IO
            set_pin_mode()
            get_gripper_value()
            is_gripper_moving()
            set_pwm_output()
            Other at parent class: `CommandGenerator`.

        # Basic
            set_transponder_mode()
            get_transponder_mode()
            Other at parent class: `CommandGenerator`.

        # Servo state value
            get_servo_speeds()
            get_servo_voltages()
            get_servo_status()
            get_servo_temps()

        # Coordinate transformation
            set_tool_reference()
            get_tool_reference()
            set_world_reference()
            get_world_reference()
            set_reference_frame()
            get_reference_frame()
            set_movement_type()
            get_movement_type()
            set_end_type()
            get_end_type()

        # Other
            close()
            open()
            wait() *
    """

    def __init__(
        self,
        port=None,
        baudrate=None,
        timeout=0.1,
        debug=False,
        thread_lock=True,
        unoq_bridge=False,
        uno_r4=False,
    ):
        """
        Args:
            port     : port string
            baudrate : baud rate string, default '115200'; UNO Q Bridge defaults to 1000000
            timeout  : default 0.1
            debug    : whether show debug info
            unoq_bridge: use Arduino UNO Q Bridge RPC instead of serial port
            uno_r4: Validate base IO pins for UNO R4 WiFi instead of M5.
        """
        super(MyCobot280, self).__init__(debug)
        self.calibration_parameters = calibration_parameters
        if uno_r4:
            self.calibration_parameters = lambda **kwargs: calibration_parameters(**kwargs, uno_r4=True)
        if uno_r4 and unoq_bridge:
            raise ValueError("uno_r4 and unoq_bridge cannot be enabled together")
        self.thread_lock = thread_lock
        self.unoq_bridge = unoq_bridge
        self._serial_port = None
        self._bridge = None
        if baudrate is None:
            baudrate = 1000000 if unoq_bridge else "115200"
        self._bridge_baudrate = baudrate
        self._bridge_timeout_ms = max(1, int(float(timeout) * 1000))
        if thread_lock:
            self.lock = threading.Lock()
        if unoq_bridge:
            # Keep the original Bridge pin limits for inherited base IO methods too.
            self.calibration_parameters = lambda **kwargs: calibration_parameters(**kwargs, unoq_bridge=True)
            try:
                from arduino.app_utils import Bridge
            except ImportError as exc:
                raise RuntimeError(
                    "unoq_bridge=True requires arduino.app_utils.Bridge "
                    "on Arduino UNO Q Debian/App Lab"
                ) from exc
            self._bridge = Bridge
            return
        import serial
        self._serial_port = serial.Serial()
        self._serial_port.port = port
        self._serial_port.baudrate = baudrate
        self._serial_port.timeout = timeout
        self._serial_port.rts = False
        self._serial_port.open()
        time.sleep(1.5)  # use to 280 AR

    _write = write
    _read = read

    def _format_bridge_hex(self, frame):
        frame = "".join(str(frame).split()).upper()
        return " ".join(frame[i:i + 2] for i in range(0, len(frame), 2))

    def _bridge_rpc_timeout(self):
        return max(2.0, self._bridge_timeout_ms / 1000.0 + 1.0)

    def _bridge_xfer(self, real_command):
        frame = bytes(self._flatten(real_command)).hex().upper()
        self.log.debug("_bridge_write: {}".format(self._format_bridge_hex(frame)))
        try:
            result = self._bridge.call(
                "XferBridgeMsg",
                frame,
                self._bridge_timeout_ms,
                int(self._bridge_baudrate),
                timeout=self._bridge_rpc_timeout(),
            )
        except Exception as exc:
            self.log.error("_bridge_error: {}".format(exc))
            return None
        if result is None:
            self.log.error("_bridge_error: no response")
            return None
        resp = str(result).strip().split("|", 1)[0].strip().upper()
        self.log.debug("_bridge_read : {}".format(self._format_bridge_hex(resp)))
        error_frames = {
            "FEFE035B01FA": "timeout",
            "FEFE035B02FA": "partial frame",
        }
        if resp in error_frames:
            self.log.error(
                "_bridge_error: {} raw={}".format(
                    error_frames[resp],
                    self._format_bridge_hex(resp),
                )
            )
            return None
        try:
            return bytes.fromhex(resp)
        except ValueError:
            self.log.error("_bridge_error: invalid hex response={}".format(resp))
            return None

    def _process_mycobot280_response(self, data, genre):
        res = self._process_received(data, genre)
        if res is None:
            return -1
        if res is not None and isinstance(res, list) and len(res) == 1 and genre not in [ProtocolCode.GET_BASIC_VERSION,
                                                                                         ProtocolCode.GET_JOINT_MIN_ANGLE,
                                                                                         ProtocolCode.GET_JOINT_MAX_ANGLE,
                                                                                         ProtocolCode.SOFTWARE_VERSION,
                                                                                         ProtocolCode.SET_BASIC_OUTPUT]:
            return res[0]

        if genre in [
            ProtocolCode.IS_POWER_ON,
            ProtocolCode.IS_CONTROLLER_CONNECTED,
            ProtocolCode.IS_PAUSED,  # TODO have bug: return b''
            ProtocolCode.IS_IN_POSITION,
            ProtocolCode.IS_MOVING,
            ProtocolCode.IS_SERVO_ENABLE,
            ProtocolCode.IS_ALL_SERVO_ENABLE,
            ProtocolCode.GET_SERVO_DATA,
            ProtocolCode.GET_DIGITAL_INPUT,
            ProtocolCode.GET_GRIPPER_VALUE,
            ProtocolCode.IS_GRIPPER_MOVING,
            ProtocolCode.GET_SPEED,
            ProtocolCode.GET_ENCODER,
            ProtocolCode.GET_BASIC_INPUT,
            ProtocolCode.GET_TOF_DISTANCE,
            ProtocolCode.GET_END_TYPE,
            ProtocolCode.GET_MOVEMENT_TYPE,
            ProtocolCode.GET_REFERENCE_FRAME,
            ProtocolCode.GET_FRESH_MODE,
            ProtocolCode.GET_GRIPPER_MODE,
            ProtocolCode.GET_ERROR_INFO,
            ProtocolCode.GET_COMMUNICATE_MODE,
            ProtocolCode.SET_COMMUNICATE_MODE,
            ProtocolCode.SetHTSGripperTorque,
            ProtocolCode.GetHTSGripperTorque,
            ProtocolCode.GetGripperProtectCurrent,
            ProtocolCode.InitGripper,
            ProtocolCode.SET_FOUR_PIECES_ZERO
        ]:
            return self._process_single(res)
        elif genre in [ProtocolCode.SOLVE_INV_KINEMATICS]:
            if res == [8241, 8241, 8241, 8241, 8241, 8241]:
                return 'No solution for conversion'
            return [self._int2angle(angle) for angle in res]
        elif genre in [ProtocolCode.GET_ANGLES, ProtocolCode.GET_ANGLES_PLAN]:
            return [self._int2angle(angle) for angle in res]
        elif genre in [ProtocolCode.GET_COORDS, ProtocolCode.GET_TOOL_REFERENCE, ProtocolCode.GET_COORDS_PLAN]:
            if res:
                r = []
                for idx in range(3):
                    r.append(self._int2coord(res[idx]))
                for idx in range(3, 6):
                    r.append(self._int2angle(res[idx]))
                return r
            else:
                return res
        elif genre == ProtocolCode.GET_WORLD_REFERENCE:
            if res:
                r = []
                for idx in range(3):
                    r.append(self._int2coord(res[idx]))
                for idx in range(3, 6):
                    r.append(self._int3angle(res[idx]))  # radian，/1000
                return r
            return res
        elif genre in [ProtocolCode.GET_SERVO_VOLTAGES]:
            return [self._int2coord(angle) for angle in res]
        elif genre in [ProtocolCode.GET_JOINT_MAX_ANGLE, ProtocolCode.GET_JOINT_MIN_ANGLE]:
            return self._int2coord(res[0])
        elif genre in [ProtocolCode.GET_BASIC_VERSION, ProtocolCode.SOFTWARE_VERSION, ProtocolCode.GET_ATOM_VERSION]:
            return self._int2coord(self._process_single(res))
        elif genre in [ProtocolCode.GET_REBOOT_COUNT]:
            return self._process_high_low_bytes(res)
        elif genre in [ProtocolCode.SET_BASIC_OUTPUT]:
            return 1
        elif genre in [ProtocolCode.DRAG_CLEAR_RECORD_DATA, ProtocolCode.DRAG_GET_RECORD_LEN,
                       ProtocolCode.DRAG_START_RECORD, ProtocolCode.DRAG_END_RECORD]:
            return self._parse_bytes_to_int(res)
        elif genre in [ProtocolCode.DRAG_GET_RECORD_DATA]:
            return self._split_joint_and_speed(res)
        elif genre == ProtocolCode.GET_ANGLES_COORDS:
            r = []
            for index in range(len(res)):
                if index < 6:
                    r.append(self._int2angle(res[index]))
                elif index < 9:
                    r.append(self._int2coord(res[index]))
                else:
                    r.append(self._int2angle(res[index]))
            return r
        else:
            return res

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
        real_command, has_reply, _async = super(
            MyCobot280, self)._mesg(genre, *args, **kwargs)
        if _async:
            if self.thread_lock:
                with self.lock:
                    if self.unoq_bridge:
                        self._bridge_xfer(real_command)
                    else:
                        self._write(self._flatten(real_command))
            else:
                if self.unoq_bridge:
                    self._bridge_xfer(real_command)
                else:
                    self._write(self._flatten(real_command))
            return None
        else:
            if self.thread_lock:
                with self.lock:
                    result = self._res(real_command, has_reply, genre)
            else:
                result = self._res(real_command, has_reply, genre)
            return result

    def _res(self, real_command, has_reply, genre):
        if self.unoq_bridge:
            # Match socket path: ignore has_reply; parse any valid reply frame.
            # Retry on Bridge timeout (5B) / bad frame (same budget as serial).
            try_count = 0
            while try_count < 3:
                data = self._bridge_xfer(real_command)
                if not data or len(data) < 4 or data[3] != genre:
                    try_count += 1
                    continue
                return self._process_mycobot280_response(data, genre)
            return -1
        if genre in (ProtocolCode.SET_SSID_PWD, ProtocolCode.GET_SSID_PWD,
                     ProtocolCode.SET_SERVER_PORT, ProtocolCode.GET_WIFI_IP_PORT):
            self._serial_port.reset_input_buffer()
            if genre == ProtocolCode.SET_SSID_PWD:
                # Send credentials within 200 ms without waiting for an intermediate ACK.
                self._write([0xFE, 0xFE, 2, genre, 0xFA])
                time.sleep(0.02)
            self._write(real_command)
            data = self._read(genre)
            if not data:
                return -1
            if genre == ProtocolCode.SET_SERVER_PORT and data == bytes(real_command):
                return 1
            return self._process_received(data, genre)
        if genre == ProtocolCode.BASIC_I2C_TRANSACT:
            # Protocol requires a 300 ms host wait and no retry on timeout.
            self._serial_port.reset_input_buffer()
            self._write(self._flatten(real_command))
            data = self._read(genre, timeout=0.3)
            if not data or len(data) < 4 or data[3] != genre:
                return -1
        else:
            try_count = 0
            expected_genre = genre
            while try_count < 3:
                self._serial_port.reset_input_buffer()
                self._write(self._flatten(real_command))
                data = self._read(genre)
                if not data or len(data) < 4:
                    try_count += 1
                    continue
                if data[3] != expected_genre:
                    try_count += 1
                    continue
                break
            else:
                return -1
        if genre in (
            ProtocolCode.SET_BASIC_OUTPUT,
            ProtocolCode.GET_BASIC_INPUT,
            ProtocolCode.SET_BASIC_IO_MODE,
            ProtocolCode.GET_BASIC_IO_MODE,
        ):
            return parse_basic_io_reply(real_command, data, genre)
        if genre == ProtocolCode.BASIC_I2C_TRANSACT:
            return parse_i2c_reply(real_command, data)
        return self._process_mycobot280_response(data, genre)

    # System Status
    def get_error_information(self):
        """Obtaining robot error information

        Return:
            0: No error message.
            1 ~ 6: The corresponding joint exceeds the limit position.
            16 ~ 19: Collision protection.
            32: Kinematics inverse solution has no solution.
            33 ~ 34: Linear motion has no adjacent solution.
        """
        return self._mesg(ProtocolCode.GET_ERROR_INFO, has_reply=True)

    def clear_error_information(self):
        """Clear robot error message"""
        return self._mesg(ProtocolCode.CLEAR_ERROR_INFO, has_reply=True)

    # Overall Status
    def set_free_mode(self, flag):
        """set to free mode

        Args:
            flag: 0/1
        """
        self.calibration_parameters(class_name=self.__class__.__name__, flag=flag)
        return self._mesg(ProtocolCode.SET_FREE_MODE, flag)

    def is_free_mode(self):
        """Check if it is free mode

        Return:
            0/1
        """
        return self._mesg(ProtocolCode.IS_FREE_MODE, has_reply=True)

    def set_fresh_mode(self, mode):
        """Set command refresh mode

        Args:
            mode: int.
                1 - Always execute the latest command first.
                0 - Execute instructions sequentially in the form of a queue.
        """
        self.calibration_parameters(class_name=self.__class__.__name__, mode=mode)
        return self._mesg(ProtocolCode.SET_FRESH_MODE, mode)

    def get_fresh_mode(self):
        """Query sports mode"""
        return self._mesg(ProtocolCode.GET_FRESH_MODE, has_reply=True)

    def read_next_error(self):
        """Robot Error Detection

        Return:
            list len 6.
            0 : No abnormality
            1 : Communication disconnected
            2 : Unstable communication
            3 : Servo abnormality
        """
        return self._mesg(ProtocolCode.READ_NEXT_ERROR, has_reply=True)

    # MDI mode and operation
    def get_radians(self):
        """Get the radians of all joints

        Return:
            list: A list of float radians [radian1, ...]
        """
        angles = self._mesg(ProtocolCode.GET_ANGLES, has_reply=True)
        return [round(angle * (math.pi / 180), 3) for angle in angles]

    def send_radians(self, radians, speed, _async=False):
        """Send the radians of all joints to robot arm

        Args:
            radians: a list of radian values( List[float]), length 6
            speed: (int )0 ~ 100
        """
        self.calibration_parameters(class_name=self.__class__.__name__, radians=radians, speed=speed)
        degrees = [self._angle2int(radian * (180 / math.pi))
                   for radian in radians]
        return self._mesg(ProtocolCode.SEND_ANGLES, degrees, speed, _async=_async)

    def sync_send_angles(self, degrees, speed, timeout=15):
        """Send the angle in synchronous state and return when the target point is reached
            
        Args:
            degrees: a list of degree values(List[float]), length 6.
            speed: (int) 0 ~ 100
            timeout: default 15s.
        """
        t = time.time()
        self.send_angles(degrees, speed)
        while time.time() - t < timeout:
            f = self.is_in_position(degrees, 0)
            if f == 1:
                break
            time.sleep(0.1)
        return 1

    def sync_send_coords(self, coords, speed, mode=0, timeout=15):
        """Send the coord in synchronous state and return when the target point is reached
            
        Args:
            coords: a list of coord values(List[float])
            speed: (int) 0 ~ 100
            mode: (int): 0 - angular（default）, 1 - linear
            timeout: default 15s.
        """
        t = time.time()
        self.send_coords(coords, speed, mode)
        while time.time() - t < timeout:
            if self.is_in_position(coords, 1) == 1:
                break
            time.sleep(0.1)
        return 1

    def get_angles_coords(self):
        """Get joint angles and coordinates"""
        return self._mesg(ProtocolCode.GET_ANGLES_COORDS, has_reply=True)

    # Basic for raspberry pi.
    def gpio_init(self):
        """Init GPIO module, and set BCM mode."""
        import RPi.GPIO as GPIO  # type: ignore

        GPIO.setmode(GPIO.BCM)
        self.gpio = GPIO

    def gpio_output(self, pin, v):
        """Set GPIO output value.

        Args:
            pin: (int)pin number.
            v: (int) 0 / 1
        """
        self.gpio.setup(pin, self.gpio.OUT)
        self.gpio.output(pin, v)

    # JOG mode and operation
    def jog_rpy(self, end_direction, direction, speed, _async=False):
        """Rotate the end around a fixed axis in the base coordinate system

        Args:
            end_direction (int):  Roll, Pitch, Yaw (1-3)
            direction (int): 1 - forward rotation, 0 - reverse rotation
            speed (int): 1 ~ 100
        """
        self.calibration_parameters(class_name=self.__class__.__name__, end_direction=end_direction, direction=direction, speed=speed)
        return self._mesg(ProtocolCode.JOG_ABSOLUTE, end_direction, direction, speed, _async=_async)

    def jog_increment_angle(self, joint_id, increment, speed, _async=False):
        """ angle step mode

        Args:
            joint_id: int 1-6.
            increment: Angle increment value
            speed: int (0 - 100)
        """
        self.calibration_parameters(class_name=self.__class__.__name__, id=joint_id, increment_angle=increment, speed=speed)
        scaled_increment = self._angle2int(increment)
        scaled_increment = max(min(scaled_increment, 32767), -32768)
        return self._mesg(ProtocolCode.JOG_INCREMENT, joint_id, [scaled_increment], speed, _async=_async)

    def jog_increment_coord(self, id, increment, speed, _async=False):
        """coord step mode

        Args:
            id: axis id 1 - 6.
            increment: Coord increment value
            speed: int (1 - 100)
        """
        self.calibration_parameters(class_name=self.__class__.__name__, id=id, increment_coord=increment, speed=speed)
        if id <= 3:
            value = self._coord2int(increment)
        else:
            scaled_increment = self._angle2int(increment)
            value = max(min(scaled_increment, 32767), -32768)
        return self._mesg(ProtocolCode.JOG_INCREMENT_COORD, id, [value], speed, _async=_async)

    def set_HTS_gripper_torque(self, torque):
        """Set new adaptive gripper torque

        Args:
            torque (int): 150 ~ 980

        Return:
            0: Set failed
            1: Set successful
        """
        self.calibration_parameters(class_name=self.__class__.__name__, torque=torque)
        return self._mesg(ProtocolCode.SetHTSGripperTorque, [torque], has_reply=True)

    def get_HTS_gripper_torque(self):
        """Get gripper torque

        Returns:
            int: 150 ~ 980
        """
        return self._mesg(ProtocolCode.GetHTSGripperTorque, has_reply=True)

    def get_gripper_protect_current(self):
        """Get the gripper protection current

        Returns:
            int: 1 ~ 500
        """
        return self._mesg(ProtocolCode.GetGripperProtectCurrent, has_reply=True)

    def init_gripper(self):
        """Initialize gripper

        Returns:
            int: 0 or 1 (1 - success)
        """
        return self._mesg(ProtocolCode.InitGripper, has_reply=True)

    def set_gripper_protect_current(self, current):
        """Set the gripper protection current

        Args:
            current (int): 1 ~ 500
        """
        self.calibration_parameters(class_name=self.__class__.__name__, current=current)

        return self._mesg(ProtocolCode.SetGripperProtectCurrent, [current])

    # Atom IO
    def set_pin_mode(self, pin_no, pin_mode):
        """Set the state mode of the specified pin in atom.

        Args:
            pin_no   (int): pin number.
            pin_mode (int): 0 - input, 1 - output, 2 - input_pullup
        """
        self.calibration_parameters(class_name=self.__class__.__name__, pin_mode=pin_mode)
        return self._mesg(ProtocolCode.SET_PIN_MODE, pin_no, pin_mode)

    def get_gripper_value(self, gripper_type=1):
        """Get the value of gripper.

        Args:
            gripper_type (int): default 1
                1: Adaptive gripper
                3: Parallel gripper
                4: Flexible gripper

        Return:
            gripper value (int)
        """
        self.calibration_parameters(class_name=self.__class__.__name__, gripper_type=gripper_type)
        return self._mesg(ProtocolCode.GET_GRIPPER_VALUE, gripper_type, has_reply=True)

    def is_gripper_moving(self):
        """Judge whether the gripper is moving or not

        Returns:
            0 - not moving
            1 - is moving
            -1- error data
        """
        return self._mesg(ProtocolCode.IS_GRIPPER_MOVING, has_reply=True)

    def set_pwm_output(self, channel, frequency, pin_val):
        """ PWM control

        Args:
            channel (int): IO number.
            frequency (int): clock frequency
            pin_val (int): Duty cycle 0 ~ 256; 128 means 50%
        """
        return self._mesg(ProtocolCode.SET_PWM_OUTPUT, channel, [frequency], pin_val)

    # communication mode
    def set_transponder_mode(self, mode):
        """Set basic communication mode

        Args:
            mode: 0 - Turn off transparent transmission，1 - Open transparent transmission
        """
        self.calibration_parameters(class_name=self.__class__.__name__, mode=mode)
        return self._mesg(ProtocolCode.SET_COMMUNICATE_MODE, mode, has_reply=True)

    def get_transponder_mode(self):
        return self._mesg(ProtocolCode.GET_COMMUNICATE_MODE, has_reply=True)

    # g9 servo
    def move_round(self):
        """Drive the 9g steering gear clockwise for one revolution
        """
        return self._mesg(ProtocolCode.move_round)

    def set_four_pieces_zero(self):
        """Set the zero position of the four-piece motor

        Returns:
            int: 0 or 1 (1 - success)
        """
        return self._mesg(ProtocolCode.SET_FOUR_PIECES_ZERO, has_reply=True)

    # Running Status and Settings
    def set_joint_max(self, id, angle):
        """Set the joint maximum angle

        Args:
            id: int.
                Joint id 1 - 6
                for gripper: Joint id 7
            angle: 0 ~ 180
        """
        self.calibration_parameters(class_name=self.__class__.__name__, id=id, angle=angle)
        return self._mesg(ProtocolCode.SET_JOINT_MAX, id, angle)

    def set_joint_min(self, id, angle):
        """Set the joint minimum angle

        Args:
            id: int.
                Joint id 1 - 6
                for gripper: Joint id 7
            angle: 0 ~ 180
        """
        self.calibration_parameters(class_name=self.__class__.__name__, id=id, angle=angle)
        return self._mesg(ProtocolCode.SET_JOINT_MIN, id, angle)

    # servo state value
    def get_servo_speeds(self):
        """Get joint speed

        Return:
            A list unit step/s
        """
        return self._mesg(ProtocolCode.GET_SERVO_SPEED, has_reply=True)

    def get_servo_voltages(self):
        """Get joint voltages

        Return:
            A list volts < 24 V
        """
        return self._mesg(ProtocolCode.GET_SERVO_VOLTAGES, has_reply=True)

    def get_servo_status(self):
        """Get joint status

        Return:
            [voltage, sensor, temperature, current, angle, overload], a value of 0 means no error, a value of 1 indicates an error
        """
        return self._mesg(ProtocolCode.GET_SERVO_STATUS, has_reply=True)

    def get_servo_temps(self):
        """Get joint temperature

        Return:
            A list unit ℃
        """
        return self._mesg(ProtocolCode.GET_SERVO_TEMPS, has_reply=True)

    # Coordinate transformation
    def set_tool_reference(self, coords):
        """Set tool coordinate system

        Args:
            coords: a list of coords value(List[float])
                    [x(mm), y, z, rx(angle), ry, rz]
        """
        self.calibration_parameters(class_name=self.__class__.__name__, tool_coords=coords)
        coord_list = []
        for idx in range(3):
            coord_list.append(self._coord2int(coords[idx]))
        for angle in coords[3:]:
            coord_list.append(self._angle2int(angle))
        return self._mesg(ProtocolCode.SET_TOOL_REFERENCE, coord_list)

    def get_tool_reference(self):
        """Get tool coordinate system """
        return self._mesg(ProtocolCode.GET_TOOL_REFERENCE, has_reply=True)

    def set_world_reference(self, coords):
        """Set the world coordinate system

        Args:
            coords: a list of coords value(List[float])
                    [x(mm), y, z, rx(angle), ry, rz]\n
        """
        self.calibration_parameters(class_name=self.__class__.__name__, world_coords=coords)
        coord_list = []
        for idx in range(3):
            coord_list.append(self._coord2int(coords[idx]))
        for angle in coords[3:]:
            coord_list.append(self._angle3int(angle))
        return self._mesg(ProtocolCode.SET_WORLD_REFERENCE, coord_list)

    def get_world_reference(self):
        """Get the world coordinate system"""
        return self._mesg(ProtocolCode.GET_WORLD_REFERENCE, has_reply=True)

    def set_reference_frame(self, rftype):
        """Set the base coordinate system

        Args:
            rftype: 0 - base 1 - tool.
        """
        self.calibration_parameters(class_name=self.__class__.__name__, rftype=rftype)
        return self._mesg(ProtocolCode.SET_REFERENCE_FRAME, rftype)

    def get_reference_frame(self):
        """Get the base coordinate system

        Return:
            0 - base 1 - tool.
        """
        return self._mesg(ProtocolCode.GET_REFERENCE_FRAME, has_reply=True)

    def set_movement_type(self, move_type):
        """Set movement type

        Args:
            move_type: 1 - movel, 0 - moveJ
        """
        self.calibration_parameters(class_name=self.__class__.__name__, move_type=move_type)
        return self._mesg(ProtocolCode.SET_MOVEMENT_TYPE, move_type)

    def get_movement_type(self):
        """Get movement type

        Return:
            1 - movel, 0 - moveJ
        """
        return self._mesg(ProtocolCode.GET_MOVEMENT_TYPE, has_reply=True)

    def set_end_type(self, end):
        """Set end coordinate system

        Args:
            end: int
                0 - flange, 1 - tool
        """
        self.calibration_parameters(class_name=self.__class__.__name__, end=end)
        return self._mesg(ProtocolCode.SET_END_TYPE, end)

    def get_end_type(self):
        """Get end coordinate system

        Return:
            0 - flange, 1 - tool
        """
        return self._mesg(ProtocolCode.GET_END_TYPE, has_reply=True)

    def angles_to_coords(self, angles):
        """ Convert angles to coordinates

        Args:
            angles : A float list of all angle.

        Return:
            list: A float list of all coordinates.
        """
        self.calibration_parameters(class_name=self.__class__.__name__, angles=angles)
        angles = [self._angle2int(angle) for angle in angles]
        return self._mesg(ProtocolCode.GET_COORDS, angles, has_reply=True)

    def solve_inv_kinematics(self, target_coords, current_angles):
        """ Convert target coordinates to angles

        Args:
            target_coords: A float list of all coordinates.
            current_angles : A float list of all angle.

        Return:
            list: A float list of all angle.
        """
        self.calibration_parameters(class_name=self.__class__.__name__, coords=target_coords, angles=current_angles)
        angles = [self._angle2int(angle) for angle in current_angles]
        coord_list = []
        for idx in range(3):
            coord_list.append(self._coord2int(target_coords[idx]))
        for angle in target_coords[3:]:
            coord_list.append(self._angle2int(angle))
        return self._mesg(ProtocolCode.SOLVE_INV_KINEMATICS, coord_list, angles, has_reply=True)

    def set_vision_mode(self, flag):
        """Set the visual tracking mode to limit the posture flipping of send_coords in refresh mode.
        (Only for visual tracking function)

        Args:
            flag: 0/1; 0 - close; 1 - open
        """
        self.calibration_parameters(class_name=self.__class__.__name__, flag=flag)
        return self._mesg(ProtocolCode.SET_VISION_MODE, flag)

    def is_torque_gripper(self):
        """Whether it is a force-controlled gripper

        Return:
            1 - Force control (gripper version is greater than or equal to 3.40)
            0 - Non-force control (gripper version is less than or equal to 3.10)
            -1 - Unknown gripper type or failed to read the gripper version
        """
        try:
            major_version = self.get_servo_data(7, 0)
            minor_version = self.get_servo_data(7, 1)
        except Exception:
            return -1

        if (isinstance(major_version, bool) or
                isinstance(minor_version, bool) or
                not isinstance(major_version, (int, float)) or
                not isinstance(minor_version, (int, float)) or
                not math.isfinite(major_version) or
                not math.isfinite(minor_version) or minor_version < 0):
            return -1
        if major_version != 3 or 10 < minor_version < 40:
            self.log.warning(
                "Unknown gripper type: %s.%s", major_version, minor_version
            )
            return -1
        return int(minor_version >= 40)

    def set_gripper_state(self, flag, speed, _type_1=None, is_torque=None):
        """Set gripper switch state

        Args:
            flag  (int): 0 - open, 1 - close, 254 - release
            speed (int): 0 ~ 100
            _type_1 (int): default 1
                1 : Adaptive gripper. default to adaptive gripper
                2 : 5 finger dexterous hand
                3 : Parallel gripper, this parameter can be omitted
                4 : Flexible gripper
            is_torque (int): When there is no type parameter, this parameter can be omitted.
                1: Force control
                0: Non-force control
        """
        self.calibration_parameters(class_name=self.__class__.__name__, flag_gripper=flag, gripper_speed=speed, _type_1=_type_1,
                                    is_torque=is_torque)
        args = [flag, speed]
        if _type_1 is not None:
            args.append(_type_1)
        if is_torque is not None:
            args.append(is_torque)
        return self._mesg(ProtocolCode.SET_GRIPPER_STATE, *args)

    def set_gripper_value(self, gripper_value, speed, gripper_type=None, is_torque=None):
        """Set gripper value

        Args:
            gripper_value (int): 0 ~ 100
            speed (int): 0 ~ 100
            gripper_type (int): default 1
                1: Adaptive gripper
                3: Parallel gripper, this parameter can be omitted
                4: Flexible gripper
            is_torque (int): When there is no type parameter, this parameter can be omitted.
                1: Force control
                0: Non-force control
        """
        self.calibration_parameters(class_name=self.__class__.__name__, gripper_value=gripper_value, gripper_speed=speed,
                                    gripper_type=gripper_type, is_torque=is_torque)
        args = [gripper_value, speed]
        if gripper_type is not None:
            args.append(gripper_type)
        if is_torque is not None:
            args.append(is_torque)
        return self._mesg(ProtocolCode.SET_GRIPPER_VALUE, *args, has_reply=True)

    def drag_start_record(self):  # TODO need test 2024/11/15
        """Start track recording

        Return:
            Recording queue length
        """

        return self._mesg(ProtocolCode.DRAG_START_RECORD, has_reply=True)

    def drag_end_record(self):  # TODO need test 2024/11/15
        """End track recording

        Return:
             Recording queue length
        """

        return self._mesg(ProtocolCode.DRAG_END_RECORD, has_reply=True)

    def drag_get_record_data(self):  # TODO need test 2024/11/15
        """Get the recorded track

        Return:
            List of potential values (encoder values) and operating speeds of each joint
            eg: [[J1_encoder,J2_encoder,J3_encoder,J4_encoder, J5_encoder, J6_encoder],[J1_run_speed, J2_run_speed, J3_run_speed, J4_run_speed, J5_run_speed, J6_run_speed]]
        """

        return self._mesg(ProtocolCode.DRAG_GET_RECORD_DATA, has_reply=True)

    def drag_get_record_len(self):  # TODO need test 2024/11/15
        """Get the total number of recorded points

        Return:
            Recording queue length
        """

        return self._mesg(ProtocolCode.DRAG_GET_RECORD_LEN, has_reply=True)

    def drag_clear_record_data(self):  # TODO need test 2024/11/15
        """Clear recording track

        Return:
            Recording queue length 0
        """

        return self._mesg(ProtocolCode.DRAG_CLEAR_RECORD_DATA, has_reply=True)

    def get_reboot_count(self):
        """Read reboot count

        Return:
            reboot count
        """
        return self._mesg(ProtocolCode.GET_REBOOT_COUNT, has_reply=True)

    def get_angles_plan(self):
        """ Get the angle plan of all joints.

        Return:
            list: A float list of all angle.
        """
        return self._mesg(ProtocolCode.GET_ANGLES_PLAN, has_reply=True)

    def get_coords_plan(self):
        """Get the coords plan from robot arm, coordinate system based on base.

        Return:
            list : A float list of coord .[x, y, z, rx, ry, rz]
        """
        return self._mesg(ProtocolCode.GET_COORDS_PLAN, has_reply=True)

    def get_modify_version(self):
        """get modify version

        Return: int
        """
        return self._mesg(ProtocolCode.MODIFY_VERSION, has_reply=True)

    def clear_queue(self):
        """Clear Queue Data"""
        return self._mesg(ProtocolCode.CLEAR_COMMAND_QUEUE, has_reply=True)

    def check_async_or_sync(self):
        """Check whether it is synchronous or asynchronous

        Return:
            1 : synchronous
            0 : asynchronous
        """
        return self._mesg(ProtocolCode.CHECK_ASYNC_OR_SYNC, has_reply=True)

    def gripper_stop(self):
        """Stop gripper"""
        return self.set_gripper_value(0, 0, gripper_type=1, is_torque=1)

    def backup_servo_params(self, servo_id):
        """To back up servo parameters, the firmware version must be greater than 7.4.0.
        (Confirm use of existing parameters.)

        Args:
            servo_id (int): 1 - 6, 254 - all servo
        """
        self.calibration_parameters(class_name=self.__class__.__name__, servo_id=servo_id)
        return self._mesg(ProtocolCode.BACKUP_SERVO_PARAMS, servo_id)

    def restore_servo_params(self, servo_id):
        """To restore servo parameters, the firmware version must be greater than 7.4.0.
        (This function is effective only if a parameter backup has been performed.)

        Args:
            servo_id (int): 1 - 6, 254 - all servo
        """
        self.calibration_parameters(class_name=self.__class__.__name__, servo_id=servo_id)
        return self._mesg(ProtocolCode.RESUME_SERVO_PARAMS, servo_id)

    def get_wifi_ip_port(self):
        """Return (IPv4 string, TCP port) on UNO R4 WiFi V1.0.1+, or -1 on failure.

        The IP is "0.0.0.0" until assigned. The saved port is still returned.
        """
        if self.unoq_bridge:
            return -1
        return self._mesg(ProtocolCode.GET_WIFI_IP_PORT, has_reply=True)

    def get_basic_modify_version(self):
        """Get basic firmware version"""
        return self._mesg(ProtocolCode.GET_BASIC_MODIFY_VERSION, has_reply=True)

    def set_basic_io_mode(self, pin_no, pin_mode):
        """Set basic io mode for M5 version.

        Args:
            pin_no: pin port number.
            pin_mode: 0 / 1
        """
        self.calibration_parameters(class_name=self.__class__.__name__, set_pin_no_basic_io_mode=pin_no, pin_io_mode=pin_mode)
        return self._mesg(ProtocolCode.SET_BASIC_IO_MODE, pin_no, pin_mode)

    def get_basic_io_mode(self, pin_no):
        """Get basic io mode for M5 version.

        Args:
            pin_no: (int) pin port number.
        """
        self.calibration_parameters(class_name=self.__class__.__name__, pin_no_basic_io_mode=pin_no)
        return self._mesg(ProtocolCode.GET_BASIC_IO_MODE, pin_no, has_reply=True)

    def get_i2c_data(self, addr, reg, data_len):
        """Read bytes from a base I2C device.

        Args:
            addr: 7-bit I2C address, 0x00 ~ 0x7D.
            reg: register address. 0xFFFF means no register write.
            data_len: number of bytes to read, 1 ~ 32 (0x01 ~ 0x20).
        """
        self.calibration_parameters(
            class_name=self.__class__.__name__,
            i2c_addr=addr,
            i2c_reg=reg,
            i2c_len=data_len,
        )
        reg_high = (reg >> 8) & 0xFF
        reg_low = reg & 0xFF
        return self._mesg(
            ProtocolCode.BASIC_I2C_TRANSACT,
            0x00,
            addr,
            reg_high,
            reg_low,
            data_len,
            has_reply=True,
        )

    def set_i2c_data(self, addr, reg, data):
        """Write bytes to a base I2C device.

        Args:
            addr: 7-bit I2C address, 0x00 ~ 0x7D.
            reg: register address. 0xFFFF means no register write.
            data: byte list, length 1 ~ 32 (0x01 ~ 0x20).

        Returns:
            1 on success, [0, error_code] on a device error, or -1 for a missing
            or invalid reply. Error codes are 1 (no slave ACK), 2 (timeout)
            and 3 (invalid parameter).
        """
        self.calibration_parameters(
            class_name=self.__class__.__name__,
            i2c_addr=addr,
            i2c_reg=reg,
            i2c_data=data,
        )
        reg_high = (reg >> 8) & 0xFF
        reg_low = reg & 0xFF
        return self._mesg(
            ProtocolCode.BASIC_I2C_TRANSACT,
            0x01,
            addr,
            reg_high,
            reg_low,
            len(data),
            *data,
            has_reply=True,
        )

    # Other
    def wait(self, t):
        time.sleep(t)
        return self

    def close(self):
        if self.unoq_bridge:
            return
        self._serial_port.close()

    def open(self):
        if self.unoq_bridge:
            return
        self._serial_port.open()

    def go_home(self):
        return self.send_angles([0, 0, 0, 0, 0, 0], 10)
