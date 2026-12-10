import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from pymycobot.common import ProtocolCode
from pymycobot.error import MercuryDataException
from pymycobot.mercury import Mercury
from pymycobot.mercury_api import MercuryCommandGenerator
from pymycobot.mercurysocket import MercurySocket


def make_robot():
    robot = object.__new__(Mercury)
    MercuryCommandGenerator.__init__(robot)
    robot._serial_port = SimpleNamespace(baudrate=115200)
    return robot


def frame(robot, command, payload):
    result = [0xFE, 0xFE, len(payload) + 3, command] + payload
    return bytearray(result + robot.crc_check(result))


@pytest.mark.parametrize("sync_mode", [True, False])
def test_change_baud_complete_reply_frames(sync_mode):
    robot = make_robot()
    robot.sync_mode = sync_mode
    sent = []
    def send(genre, command):
        sent.append((list(command), robot._serial_port.baudrate))
        robot.write_command.append(genre)
        if genre == ProtocolCode.SET_SERIAL_BAUD:
            replies = [frame(robot, genre, [0xFF, 1])]
        else:
            replies = [frame(robot, genre, [0, 15, 66, 64])]
        robot.read_command.extend((reply, time.time()) for reply in replies)
    robot._send_command = send

    assert robot.set_serial_baud(1000000) == 1
    assert sent[0][0][:8] == [0xFE, 0xFE, 7, 0x9D, 0, 15, 66, 64]
    assert sent[0][1] == 115200
    assert sent[1][0][:4] == [0xFE, 0xFE, 3, 0x9E]
    assert sent[1][1] == 1000000
    assert all(command[-2:] == robot.crc_check(command[:-2]) for command, _ in sent)


@pytest.mark.parametrize("baud", [0, 115201, -1, "115200", 115200.0])
def test_invalid_baud_is_not_sent(baud):
    robot = make_robot()
    robot._mesg = Mock()
    with pytest.raises(MercuryDataException):
        robot.set_serial_baud(baud)
    robot._mesg.assert_not_called()


def test_rejected_baud_leaves_connection_unchanged():
    robot = make_robot()
    robot._mesg = Mock(return_value=0)
    assert robot.set_serial_baud(230400) == 0
    assert robot._serial_port.baudrate == 115200
    robot._mesg.assert_called_once()


@pytest.mark.parametrize("reply", [None, -1])
def test_missing_setting_reply_reports_uncertain_state(reply):
    robot = make_robot()
    robot._mesg = Mock(return_value=reply)
    with pytest.raises(RuntimeError, match="could not be confirmed"):
        robot.set_serial_baud(230400)
    assert robot._serial_port.baudrate == 115200


@pytest.mark.parametrize("readback", [None, 115200])
def test_failed_readback_does_not_claim_success(readback):
    robot = make_robot()
    robot._mesg = Mock(side_effect=[1, readback])
    with pytest.raises(RuntimeError, match="could not be confirmed"):
        robot.set_serial_baud(230400)
    assert robot._serial_port.baudrate == 230400


def test_socket_rejects_serial_baud_setter():
    robot = object.__new__(MercurySocket)
    robot._mesg = Mock()
    with pytest.raises(NotImplementedError):
        robot.set_serial_baud(115200)
    robot._mesg.assert_not_called()


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
def test_get_baud_does_not_treat_ack_as_baud(robot_class):
    robot = object.__new__(robot_class)
    robot._mesg = Mock(return_value=1)
    assert robot.get_serial_baud() is None


@pytest.mark.parametrize("sync_mode", [True, False])
def test_socket_reads_serial_baud_from_complete_reply_frames(sync_mode):
    robot = object.__new__(MercurySocket)
    MercuryCommandGenerator.__init__(robot)
    robot.sync_mode = sync_mode
    def send(genre, command):
        robot.write_command.append(genre)
        replies = [frame(robot, genre, [0, 15, 66, 64])]
        robot.read_command.extend((reply, time.time()) for reply in replies)
    robot._send_command = send
    assert robot.get_serial_baud() == 1000000


@pytest.mark.parametrize("baud", [115200, 230400, 460800, 921600, 1000000])
def test_whitelisted_baud_values_are_sent_and_verified(baud):
    robot = make_robot()
    robot._mesg = Mock(side_effect=[1, baud])
    assert robot.set_serial_baud(baud) == 1
    robot._mesg.assert_any_call(ProtocolCode.SET_SERIAL_BAUD, *baud.to_bytes(4, "big"))
    assert robot._serial_port.baudrate == baud


def test_local_switch_failure_reports_uncertain_state():
    robot = make_robot()
    class Port:
        @property
        def baudrate(self):
            return 115200

        @baudrate.setter
        def baudrate(self, value):
            raise OSError("serial port unavailable")
    robot._serial_port = Port()
    robot._mesg = Mock(return_value=1)
    with pytest.raises(RuntimeError, match="device and host baud rates may differ"):
        robot.set_serial_baud(230400)
    robot._mesg.assert_called_once()


