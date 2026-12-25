import sys
import types

import pytest

import pymycobot.mycobot280 as mycobot280_module
from pymycobot.error import MyCobot280DataException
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
        self.writes = []

    def open(self):
        return None

    def isOpen(self):
        return True

    def reset_input_buffer(self):
        self._offset = 0

    def write(self, command):
        request = bytes(command)
        self.writes.append(request)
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
    return robot, fake_serial


def test_get_i2c_data_returns_list(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0x00, 0x10, 0x02, 0xFA])
    robot, fake_serial = make_serial_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x05, 0xC4, 0x01, 0x12, 0x34, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0x10, 2) == [0x12, 0x34]
    assert robot.get_i2c_data(addr=0x50, reg=0x10, data_len=2) == [0x12, 0x34]
    assert fake_serial.writes == [request, request]


def test_set_i2c_data_returns_one(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x09, 0xC4, 0x01, 0x50, 0x00, 0x10, 0x02, 0x01, 0x02, 0xFA])
    robot, fake_serial = make_serial_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x03, 0xC4, 0x01, 0xFA])},
    )

    assert robot.set_i2c_data(0x50, 0x10, [0x01, 0x02]) == 1
    assert fake_serial.writes == [request]


def test_get_i2c_data_supports_no_register(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0xFF, 0xFF, 0x01, 0xFA])
    robot, _fake_serial = make_serial_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x01, 0xAB, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0xFFFF, 1) == [0xAB]


def test_get_i2c_data_sends_16bit_register(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0x01, 0x23, 0x01, 0xFA])
    robot, fake_serial = make_serial_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x01, 0xCD, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0x0123, 1) == [0xCD]
    assert fake_serial.writes == [request]


@pytest.mark.parametrize("error_code", [1, 2, 3])
def test_i2c_returns_protocol_error_code(monkeypatch, error_code):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0x00, 0x10, 0x01, 0xFA])
    robot, _fake_serial = make_serial_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x00, error_code, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0x10, 1) == error_code


@pytest.mark.parametrize("error_code", [1, 2, 3])
def test_set_i2c_data_returns_status_and_error_code(monkeypatch, error_code):
    request = bytes([0xFE, 0xFE, 0x08, 0xC4, 0x01, 0x50, 0x00, 0x10, 0x01, 0xAA, 0xFA])
    robot, _fake_serial = make_serial_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x00, error_code, 0xFA])},
    )

    assert robot.set_i2c_data(0x50, 0x10, [0xAA]) == [0, error_code]


def test_i2c_no_reply_returns_minus_one_without_retry(monkeypatch):
    robot, fake_serial = make_serial_robot(monkeypatch, {})

    assert robot.get_i2c_data(0x50, 0x10, 1) == -1
    assert len(fake_serial.writes) == 1
    assert robot.set_i2c_data(0x50, 0x10, [0xAA]) == -1
    assert len(fake_serial.writes) == 2


def test_i2c_rejects_invalid_address(monkeypatch):
    robot, fake_serial = make_serial_robot(monkeypatch, {})

    with pytest.raises(MyCobot280DataException):
        robot.get_i2c_data(0x7E, 0x10, 1)
    assert fake_serial.writes == []


def test_i2c_rejects_invalid_write_data(monkeypatch):
    robot, fake_serial = make_serial_robot(monkeypatch, {})

    with pytest.raises(MyCobot280DataException):
        robot.set_i2c_data(0x50, 0x10, [])
    assert fake_serial.writes == []
