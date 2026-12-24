import pytest

import pymycobot.mecharmsocket as mecharmsocket_module
from pymycobot.error import MechArmDataException
from pymycobot.mecharmsocket import MechArmSocket


class FakeSock:
    def __init__(self, replies):
        self.replies = replies
        self._reply = b""

    def settimeout(self, _timeout):
        return None

    def fileno(self):
        return 1

    def sendall(self, command):
        self._reply = self.replies.get(bytes(command), b"")

    def recv(self, _size):
        return self._reply

    def close(self):
        return None


def make_socket_robot(monkeypatch, replies):
    fake_sock = FakeSock(replies)
    monkeypatch.setattr(
        mecharmsocket_module.MechArmSocket,
        "connect_socket",
        lambda self: fake_sock,
    )
    return MechArmSocket("127.0.0.1", 9000)


def test_socket_get_basic_input_returns_pin_and_level(monkeypatch):
    robot = make_socket_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x03, 0xA1, 0x23, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA1, 0x23, 0x00, 0xFA])},
    )

    assert robot.get_basic_input(35) == [35, 0]


def test_socket_set_basic_output_returns_echoed_pin_and_signal(monkeypatch):
    robot = make_socket_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x01, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x01, 0xFA])},
    )

    assert robot.set_basic_output(2, 1) == [2, 1]


def test_socket_get_basic_io_mode_returns_pin_and_mode(monkeypatch):
    robot = make_socket_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x03, 0xA3, 0x02, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA3, 0x02, 0x01, 0xFA])},
    )

    assert robot.get_basic_io_mode(2) == [2, 1]


def test_socket_set_basic_io_mode_returns_echoed_pin_and_mode(monkeypatch):
    robot = make_socket_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x04, 0xA2, 0x02, 0x01, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA2, 0x02, 0x01, 0xFA])},
    )

    assert robot.set_basic_io_mode(2, 1) == [2, 1]


def test_socket_get_basic_io_mode_pin_mismatch_returns_minus_one(monkeypatch):
    robot = make_socket_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x03, 0xA3, 0x02, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA3, 0x05, 0x01, 0xFA])},
    )

    assert robot.get_basic_io_mode(2) == -1


def test_socket_set_basic_output_signal_mismatch_returns_minus_one(monkeypatch):
    robot = make_socket_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x01, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x00, 0xFA])},
    )

    assert robot.set_basic_output(2, 1) == -1


def test_socket_get_basic_input_no_reply_returns_minus_one(monkeypatch):
    robot = make_socket_robot(monkeypatch, {})

    assert robot.get_basic_input(35) == -1


def test_socket_set_basic_io_mode_rejects_output_on_pin_35(monkeypatch):
    robot = make_socket_robot(monkeypatch, {})

    with pytest.raises(MechArmDataException):
        robot.set_basic_io_mode(35, 1)


def test_socket_get_basic_modify_version_returns_raw_value(monkeypatch):
    robot = make_socket_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x02, 0xC5, 0xFA]): bytes([0xFE, 0xFE, 0x03, 0xC5, 0x00, 0xFA])},
    )

    assert robot.get_basic_modify_version() == 0
