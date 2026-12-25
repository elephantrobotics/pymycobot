import pytest

import pymycobot.mycobot280socket as mycobot280socket_module
from pymycobot.error import MyCobot280DataException
from pymycobot.mycobot280socket import MyCobot280Socket


class FakeSock:
    def __init__(self, replies):
        self.replies = replies
        self._reply = b""
        self.writes = []
        self.timeouts = []

    def settimeout(self, timeout):
        self.timeouts.append(timeout)

    def fileno(self):
        return 1

    def sendall(self, command):
        request = bytes(command)
        self.writes.append(request)
        self._reply = self.replies.get(request, b"")

    def recv(self, _size):
        return self._reply

    def close(self):
        return None


def make_socket_robot(monkeypatch, replies):
    fake_sock = FakeSock(replies)
    monkeypatch.setattr(
        mycobot280socket_module.MyCobot280Socket,
        "connect_socket",
        lambda self: fake_sock,
    )
    monkeypatch.setattr(mycobot280socket_module.time, "sleep", lambda *_args, **_kwargs: None)
    robot = MyCobot280Socket("127.0.0.1", 9000, timeout=1.0)
    return robot, fake_sock


def test_socket_get_i2c_data_returns_list(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0x00, 0x10, 0x02, 0xFA])
    robot, fake_sock = make_socket_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x05, 0xC4, 0x01, 0x12, 0x34, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0x10, 2) == [0x12, 0x34]
    assert robot.get_i2c_data(addr=0x50, reg=0x10, data_len=2) == [0x12, 0x34]
    assert fake_sock.writes == [request, request]
    assert 0.3 in fake_sock.timeouts


def test_socket_set_i2c_data_returns_one(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x09, 0xC4, 0x01, 0x50, 0x00, 0x10, 0x02, 0x01, 0x02, 0xFA])
    robot, fake_sock = make_socket_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x03, 0xC4, 0x01, 0xFA])},
    )

    assert robot.set_i2c_data(0x50, 0x10, [0x01, 0x02]) == 1
    assert fake_sock.writes == [request]


def test_socket_get_i2c_data_supports_no_register(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0xFF, 0xFF, 0x01, 0xFA])
    robot, _fake_sock = make_socket_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x01, 0xAB, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0xFFFF, 1) == [0xAB]


def test_socket_get_i2c_data_sends_16bit_register(monkeypatch):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0x01, 0x23, 0x01, 0xFA])
    robot, fake_sock = make_socket_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x01, 0xCD, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0x0123, 1) == [0xCD]
    assert fake_sock.writes == [request]


@pytest.mark.parametrize("error_code", [1, 2, 3])
def test_socket_i2c_returns_protocol_error_code(monkeypatch, error_code):
    request = bytes([0xFE, 0xFE, 0x07, 0xC4, 0x00, 0x50, 0x00, 0x10, 0x01, 0xFA])
    robot, _fake_sock = make_socket_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x00, error_code, 0xFA])},
    )

    assert robot.get_i2c_data(0x50, 0x10, 1) == error_code


@pytest.mark.parametrize("error_code", [1, 2, 3])
def test_socket_set_i2c_data_returns_status_and_error_code(monkeypatch, error_code):
    request = bytes([0xFE, 0xFE, 0x08, 0xC4, 0x01, 0x50, 0x00, 0x10, 0x01, 0xAA, 0xFA])
    robot, _fake_sock = make_socket_robot(
        monkeypatch,
        {request: bytes([0xFE, 0xFE, 0x04, 0xC4, 0x00, error_code, 0xFA])},
    )

    assert robot.set_i2c_data(0x50, 0x10, [0xAA]) == [0, error_code]


def test_socket_i2c_no_reply_returns_minus_one_without_retry(monkeypatch):
    robot, fake_sock = make_socket_robot(monkeypatch, {})

    assert robot.get_i2c_data(0x50, 0x10, 1) == -1
    assert len(fake_sock.writes) == 1
    assert robot.set_i2c_data(0x50, 0x10, [0xAA]) == -1
    assert len(fake_sock.writes) == 2


def test_socket_i2c_rejects_invalid_address(monkeypatch):
    robot, fake_sock = make_socket_robot(monkeypatch, {})

    with pytest.raises(MyCobot280DataException):
        robot.get_i2c_data(0x7E, 0x10, 1)
    assert fake_sock.writes == []


def test_socket_i2c_rejects_invalid_write_data(monkeypatch):
    robot, fake_sock = make_socket_robot(monkeypatch, {})

    with pytest.raises(MyCobot280DataException):
        robot.set_i2c_data(0x50, 0x10, [])
    assert fake_sock.writes == []
