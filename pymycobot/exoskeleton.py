import logging
import threading

import serial

from pymycobot import exoskeleton_protocol as protocol
from pymycobot.error import calibration_parameters
# Preserve explicit imports from pymycobot.exoskeleton.
from pymycobot.exoskeleton_protocol import (
    CMD_GET_ALL_DATA as CMD_GET_ALL_DATA,
    CMD_GET_ARM_DATA as CMD_GET_ARM_DATA,
    CMD_GET_JOINT_DATA as CMD_GET_JOINT_DATA,
    CMD_SET_ZERO as CMD_SET_ZERO,
    CMD_SET_COLOR as CMD_SET_COLOR,
    CMD_GET_BASIC_VERSION as CMD_GET_BASIC_VERSION,
    CMD_GET_ATOM_VERSION as CMD_GET_ATOM_VERSION,
    CMD_SET_ATOM_MATRIX as CMD_SET_ATOM_MATRIX,
    CMD_SET_MAGNETIC_DIAGNOSTIC_ENABLED as CMD_SET_MAGNETIC_DIAGNOSTIC_ENABLED,
    CMD_GET_MAGNETIC_DIAGNOSTIC_ENABLED as CMD_GET_MAGNETIC_DIAGNOSTIC_ENABLED,
    CMD_GET_MAGNETIC_DIAGNOSTIC_DATA as CMD_GET_MAGNETIC_DIAGNOSTIC_DATA,
    CMD_GET_JOINT_FIRMWARE_VERSION as CMD_GET_JOINT_FIRMWARE_VERSION,
    hex_to_signed_decimal as hex_to_signed_decimal,
    build_frame as build_frame,
    read_response as read_response,
    decode_all_data as decode_all_data,
    decode_arm_data as decode_arm_data,
    decode_joint_data as decode_joint_data,
    decode_ack as decode_ack,
    decode_version as decode_version,
    decode_atom_version as decode_atom_version,
    decode_diagnostic_ack as decode_diagnostic_ack,
    decode_diagnostic_switches as decode_diagnostic_switches,
    decode_diagnostic_data as decode_diagnostic_data,
    decode_joint_firmware_version as decode_joint_firmware_version,
)
from pymycobot.log import setup_logging


class Exoskeleton:
    """S570 serial connection with a read timeout in seconds."""

    def __init__(self, port, timeout=1.0, debug=False):
        """Open the S570 serial port at 1,000,000 baud.

        Args:
            port (str): Serial port name or device path.
            timeout (float): Read timeout in seconds. Defaults to 1.0.
            debug (bool): Log hexadecimal frames and read failures.
        """
        self._lock = threading.Lock()
        self.dataLen = 0
        self.ser = serial.Serial(port=port, baudrate=1000000, timeout=timeout)
        setup_logging(debug)
        self._debug_logger = logging.getLogger(__name__) if debug else None

    def open(self):
        """Reopen the serial port with its existing settings.

        Raises:
            serial.SerialException: The port is already open or cannot be opened.
        """
        with self._lock:
            self.ser.open()

    def close(self):
        """Close the serial port and release it."""
        with self._lock:
            self.ser.close()

    def _calibration_parameters(self, **parameters):
        calibration_parameters(class_name=self.__class__.__name__, **parameters)

    def _request(self, command, *parameters):
        with self._lock:
            frame = protocol.build_frame(command, parameters)
            if self._debug_logger is not None:
                self._debug_logger.debug("_write: %s", protocol.format_frame(frame))
            self.ser.write(frame)
            data = protocol.read_response(
                self.ser.read, command, logger=self._debug_logger
            )
            if data is not None:
                self.dataLen = len(data) + 2
            return data

    def get_all_data(self):
        """Read data from both arms.

        Returns:
            list or None: Two lists in left, right order. Each contains J1
            through J7 angles in degrees, the Atom, joystick, button 1 and
            button 2 states, and the joystick x and y values. Firmware that
            reports coordinates appends x, y, z, rx, ry and rz to each list.
            Returns None if no valid reply is received.
        """
        return protocol.decode_all_data(
            self._request(protocol.CMD_GET_ALL_DATA)
        )

    def get_arm_data(self, arm):
        """Read data from one arm.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.

        Returns:
            list or None: J1 through J7 angles in degrees, the Atom, joystick,
            button 1 and button 2 states, and the joystick x and y values.
            Firmware that reports coordinates appends x, y, z, rx, ry and rz.
            Returns None if no valid reply is received.

        Raises:
            ExoskeletonDataException: The arm identifier is out of range.
        """
        self._calibration_parameters(legacy_arm=arm)
        return protocol.decode_arm_data(
            self._request(protocol.CMD_GET_ARM_DATA, arm)
        )

    def get_joint_data(self, arm, id):
        """Read the angle of one joint.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.
            id (int): Joint identifier from 1 to 7.

        Returns:
            float or None: The joint angle in degrees, or None if no valid
            reply is received.

        Raises:
            ExoskeletonDataException: The arm or joint identifier is out
                of range.
        """
        self._calibration_parameters(legacy_arm_and_joint=(arm, id))
        return protocol.decode_joint_data(
            self._request(protocol.CMD_GET_JOINT_DATA, arm, id)
        )

    def set_zero(self, arm, id):
        """Set the current position of one joint as its zero position.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.
            id (int): Joint identifier from 1 to 7.

        Returns:
            str or None: The hexadecimal acknowledgment payload, or None if no
            valid reply is received.

        Raises:
            ExoskeletonDataException: The arm or joint identifier is out
                of range.
        """
        self._calibration_parameters(legacy_arm_and_joint=(arm, id))
        return protocol.decode_ack(
            self._request(protocol.CMD_SET_ZERO, arm, id)
        )

    def set_color(self, arm, red, green, blue):
        """Set the RGB color of the selected Atom.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.
            red (int): Red intensity from 0 to 255.
            green (int): Green intensity from 0 to 255.
            blue (int): Blue intensity from 0 to 255.

        Returns:
            str or None: The hexadecimal acknowledgment payload, or None if no
            valid reply is received.

        Raises:
            ExoskeletonDataException: The arm identifier is out of range.
            ValueError: A color channel is out of range.
        """
        self._calibration_parameters(legacy_arm=arm)
        return protocol.decode_ack(
            self._request(protocol.CMD_SET_COLOR, arm, red, green, blue)
        )

    def get_basic_version(self):
        """Read the Basic firmware major/minor version.

        Returns:
            float or None: The major/minor version, such as 1.1, or None if no
            valid reply is received.
        """
        return protocol.decode_version(
            self._request(protocol.CMD_GET_BASIC_VERSION)
        )

    def get_basic_patch_version(self):
        """Read the Basic firmware patch version.

        Returns:
            int or None: The patch number, including 0 when reported. Returns
            None if the firmware omits the patch or no valid reply is received.
        """
        return protocol.decode_version(
            self._request(protocol.CMD_GET_BASIC_VERSION), patch=True
        )

    def get_atom_version(self, arm):
        """Read the selected Atom firmware major/minor version.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.

        Returns:
            float or None: The major/minor version, such as 1.1, or None if no
            valid reply is received.

        Raises:
            ExoskeletonDataException: The arm identifier is out of range.
        """
        self._calibration_parameters(arm=arm)
        return protocol.decode_atom_version(
            self._request(protocol.CMD_GET_ATOM_VERSION, arm), arm
        )

    def get_atom_patch_version(self, arm):
        """Read the selected Atom firmware patch version.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.

        Returns:
            int or None: The patch number, including 0 when reported. Returns
            None if the firmware omits the patch or no valid reply is received.

        Raises:
            ExoskeletonDataException: The arm identifier is out of range.
        """
        self._calibration_parameters(arm=arm)
        return protocol.decode_atom_version(
            self._request(protocol.CMD_GET_ATOM_VERSION, arm), arm, patch=True
        )

    def set_atom_matrix(self, arm):
        """Set the selected Atom's matrix display.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.

        Returns:
            str or None: The hexadecimal acknowledgment payload, or None if no
            valid reply is received.
        """
        return protocol.decode_ack(
            self._request(protocol.CMD_SET_ATOM_MATRIX, arm)
        )

    def set_magnetic_diagnostic_enabled(self, arm, enabled):
        """Set the magnetic diagnostic switch for all seven joints on one arm.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.
            enabled (int): Switch value, 0 to disable or 1 to enable.

        Returns:
            int or None: The acknowledged switch value (0 or 1), or None if no
            valid reply is received.

        Raises:
            ExoskeletonDataException: The arm identifier or switch value
                is invalid.
        """
        self._calibration_parameters(arm=arm, enabled=enabled)
        return protocol.decode_diagnostic_ack(
            self._request(
                protocol.CMD_SET_MAGNETIC_DIAGNOSTIC_ENABLED, arm, enabled
            ),
            arm,
        )

    def get_magnetic_diagnostic_enabled(self, arm):
        """Read the magnetic diagnostic switches for one arm.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.

        Returns:
            list or None: Seven switch values in J1 through J7 order. A zero
            can mean the switch is off or the controller could not read it.
            Returns None if no valid reply is received.

        Raises:
            ExoskeletonDataException: The arm identifier is out of range.
        """
        self._calibration_parameters(arm=arm)
        return protocol.decode_diagnostic_switches(
            self._request(protocol.CMD_GET_MAGNETIC_DIAGNOSTIC_ENABLED, arm), arm
        )

    def get_magnetic_diagnostic_data(self, arm, output=False):
        """Read magnetic diagnostic data after enabling it for the arm.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.
            output (bool): True prints Chinese diagnostic messages.
                False disables the messages. Defaults to False.

        Returns:
            list or None: Seven (status, agc, magnitude) tuples in J1 through
            J7 order. Status bits 5, 4 and 3 indicate magnet detected, weak
            field and strong field, respectively. Disabled or unreadable joints
            report (0, 0, 0). Returns None if no valid reply is received.

        Raises:
            ExoskeletonDataException: The arm identifier is out of range or
                output is not a bool.
        """
        self._calibration_parameters(arm=arm, output=output)
        data = protocol.decode_diagnostic_data(
            self._request(protocol.CMD_GET_MAGNETIC_DIAGNOSTIC_DATA, arm), arm
        )
        if output:
            for line in protocol.format_magnetic_diagnostic_lines(arm, data):
                print(line)
        return data

    def get_joint_firmware_version(self, arm, joint_id):
        """Read the GD32 firmware version of one joint.

        Args:
            arm (int): Arm identifier, 1 for left or 2 for right.
            joint_id (int): Joint identifier from 1 to 7.

        Returns:
            str or int: A dotted major/minor version, such as "3.10", or -1
            on a timeout, an invalid reply, or a 00 00 failure placeholder.

        Raises:
            ExoskeletonDataException: The arm or joint identifier is out
                of range.
        """
        self._calibration_parameters(arm=arm, joint_id=joint_id)
        return protocol.decode_joint_firmware_version(
            self._request(protocol.CMD_GET_JOINT_FIRMWARE_VERSION, arm, joint_id),
            arm,
            joint_id,
        )
