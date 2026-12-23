import logging
import socket
import threading

from pymycobot import exoskeleton_protocol as protocol
from pymycobot.error import calibration_parameters
from pymycobot.exoskeleton_protocol import (
    hex_to_signed_decimal as hex_to_signed_decimal,
)
from pymycobot.log import setup_logging


class ExoskeletonSocket:
    """S570 Wi-Fi connection with a read timeout in seconds."""

    def __init__(self, ip='192.168.4.1', port=80, timeout=1.0, debug=False):
        """Connect to the S570 over Wi-Fi.

        Args:
            ip (str): Controller IP address. Defaults to '192.168.4.1'.
            port (int): Controller TCP port. Defaults to 80.
            timeout (float): Read timeout in seconds. Defaults to 1.0.
            debug (bool): Log hexadecimal frames and read failures.
        """
        self._lock = threading.Lock()
        self.dataLen = 0
        self._address = (ip, port)
        self._timeout = timeout
        self.client = None
        self.open()
        setup_logging(debug)
        self._debug_logger = logging.getLogger(__name__) if debug else None

    def open(self):
        """Open a new TCP socket using the original connection settings.

        Raises:
            OSError: The socket is already open or the connection fails.
        """
        with self._lock:
            if self.client is not None and self.client.fileno() != -1:
                raise OSError("S570 Wi-Fi socket is already open")

            client = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            try:
                client.connect(self._address)
                client.settimeout(self._timeout)
            except Exception:
                client.close()
                raise
            self.client = client

    def close(self):
        """Close the TCP socket and release it."""
        with self._lock:
            self.client.close()

    def _calibration_parameters(self, **parameters):
        calibration_parameters(class_name=self.__class__.__name__, **parameters)

    def _request(self, command, *parameters):
        with self._lock:
            frame = protocol.build_frame(command, parameters)
            if self._debug_logger is not None:
                self._debug_logger.debug("_write: %s", protocol.format_frame(frame))
            self.client.sendall(frame)
            data = protocol.read_response(
                self.client.recv,
                command,
                logger=self._debug_logger,
                empty_read_reason="peer closed the connection",
            )
            if data is not None:
                self.dataLen = (len(data) + 2) * 2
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
