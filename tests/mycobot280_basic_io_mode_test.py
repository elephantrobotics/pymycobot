import sys
import types

import pytest

import pymycobot.mycobot280 as mycobot280_module
from pymycobot.mycobot280 import MyCobot280


class FakeSerial:
    def __init__(self):
        self.port = None
        self.baudrate = None
        self.timeout = None
        self.rts = False
        self._reply = b""
        self._offset = 0
        self.replies = {}

    def open(self):
        return None

    def isOpen(self):
        return True

    def reset_input_buffer(self):
        self._offset = 0

    def write(self, command):
        request = bytes(command)
        self._reply = self.replies.get(request, b"")
        self._offset = 0

    def read(self, size=1):
        if self._offset >= len(self._reply):
            return b""
        next_offset = self._offset + size
        chunk = self._reply[self._offset:next_offset]
        self._offset = next_offset
        return chunk


def make_serial_robot(monkeypatch, replies):
    fake_serial = FakeSerial()
    fake_serial.replies = replies
    serial_module = types.ModuleType("serial")
    serial_module.Serial = lambda: fake_serial
    serial_module.SerialException = Exception
    monkeypatch.setitem(sys.modules, "serial", serial_module)
    monkeypatch.setattr(mycobot280_module.time, "sleep", lambda *_args, **_kwargs: None)
    robot = MyCobot280("COM_TEST", timeout=0.01)
    robot._serial_port = fake_serial
    return robot


def test_get_basic_io_mode_returns_pin_and_mode(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x03, 0xA3, 0x02, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA3, 0x02, 0x01, 0xFA])},
    )

    assert robot.get_basic_io_mode(2) == [2, 1]


def test_set_basic_io_mode_returns_echoed_pin_and_mode(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x04, 0xA2, 0x02, 0x01, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA2, 0x02, 0x01, 0xFA])},
    )

    assert robot.set_basic_io_mode(2, 1) == [2, 1]


def test_get_basic_io_mode_pin_mismatch_returns_minus_one(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x03, 0xA3, 0x02, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA3, 0x05, 0x01, 0xFA])},
    )

    assert robot.get_basic_io_mode(2) == -1


def test_set_basic_io_mode_mode_mismatch_returns_minus_one(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x04, 0xA2, 0x02, 0x01, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA2, 0x02, 0x00, 0xFA])},
    )

    assert robot.set_basic_io_mode(2, 1) == -1


def test_get_basic_io_mode_no_reply_returns_minus_one(monkeypatch):
    robot = make_serial_robot(monkeypatch, {})

    assert robot.get_basic_io_mode(2) == -1


def test_get_basic_input_returns_pin_and_level(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x03, 0xA1, 0x23, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA1, 0x23, 0x00, 0xFA])},
    )

    assert robot.get_basic_input(35) == [35, 0]


def test_set_basic_output_returns_echoed_pin_and_signal(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x01, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x01, 0xFA])},
    )

    assert robot.set_basic_output(2, 1) == [2, 1]


def test_get_basic_input_pin_mismatch_returns_minus_one(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x03, 0xA1, 0x23, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA1, 0x24, 0x00, 0xFA])},
    )

    assert robot.get_basic_input(35) == -1


def test_set_basic_output_signal_mismatch_returns_minus_one(monkeypatch):
    robot = make_serial_robot(
        monkeypatch,
        {bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x01, 0xFA]): bytes([0xFE, 0xFE, 0x04, 0xA0, 0x02, 0x00, 0xFA])},
    )

    assert robot.set_basic_output(2, 1) == -1


def test_get_basic_input_no_reply_returns_minus_one(monkeypatch):
    robot = make_serial_robot(monkeypatch, {})

    assert robot.get_basic_input(35) == -1
