import sys
import time
from types import SimpleNamespace

import pytest

from pymycobot import MyCobot280, MyCobot280Socket
from pymycobot.error import MyCobot280DataException


class Link:
    def __init__(self):
        self.writes = []
        self.chunks = []

    def open(self):
        pass

    def reset_input_buffer(self):
        pass

    def settimeout(self, timeout):
        self.timeout = timeout

    def isOpen(self):
        return True

    def fileno(self):
        return 1

    def write(self, data):
        self.writes.append(bytes(data))
        return len(data)

    sendall = write

    @property
    def in_waiting(self):
        return len(self.chunks[0]) if self.chunks else 0

    def read(self, size=1):
        if not self.chunks:
            return b''
        chunk = self.chunks.pop(0)
        if len(chunk) > size:
            self.chunks.insert(0, chunk[size:])
        return chunk[:size]

    recv = read


def make_client(transport, monkeypatch, **kwargs):
    link = Link()
    monkeypatch.setattr(time, 'sleep', lambda _: None)
    ticks = iter(range(1000000))
    monkeypatch.setattr(time, 'time', lambda: next(ticks) / 1000)
    if transport == 'usb':
        monkeypatch.setitem(sys.modules, 'serial', SimpleNamespace(Serial=lambda: link))
        robot = MyCobot280('TEST', **kwargs)
        assert int(link.baudrate) == 115200
    else:
        monkeypatch.setattr(MyCobot280Socket, 'connect_socket', lambda self: link)
        robot = MyCobot280Socket('example.invalid', **kwargs)
        assert robot.SERVER_PORT == 9000
    return robot, link


@pytest.fixture(params=['usb', 'tcp'])
def client(request, monkeypatch):
    return make_client(request.param, monkeypatch, uno_r4=True)


@pytest.mark.parametrize('transport', ['usb', 'tcp'])
@pytest.mark.parametrize('kwargs', [{}, {'uno_r4': False}])
def test_m5_pin_limits(transport, monkeypatch, kwargs):
    robot, link = make_client(transport, monkeypatch, **kwargs)
    for pin in (4, 6, 14, 18):
        with pytest.raises(MyCobot280DataException):
            robot.get_basic_input(pin)
        with pytest.raises(MyCobot280DataException):
            robot.set_basic_io_mode(pin, 1)
    for pin in (35, 36):
        with pytest.raises(MyCobot280DataException):
            robot.set_basic_output(pin, 1)
    assert not link.writes
    for pin in (1, 21, 35, 36):
        link.chunks = [bytes([254, 254, 4, 0xA1, pin, 0, 250])]
        assert robot.get_basic_input(pin) == [pin, 0]


def test_bridge_conflict():
    with pytest.raises(ValueError):
        MyCobot280(uno_r4=True, unoq_bridge=True)


@pytest.mark.parametrize('pin', range(2, 20))
def test_all_gpio(client, pin):
    robot, link = client
    for cmd, method, args, value in [
        (0xA3, robot.get_basic_io_mode, (), 1 if pin in (2, 5) else 255),
        (0xA2, robot.set_basic_io_mode, (0,), 0),
        (0xA1, robot.get_basic_input, (), 1),
        (0xA2, robot.set_basic_io_mode, (1,), 1),
        (0xA0, robot.set_basic_output, (0,), 0),
    ]:
        reply = bytes([254, 254, 4, cmd, pin, value, 250])
        link.chunks = [reply[:2], reply[2:]]
        assert method(pin, *args) == [pin, value]
        assert link.writes[-1] == bytes([254, 254, 3 + len(args), cmd, pin, *args, 250])


def test_limits(client):
    robot, link = client
    for pin in (-1, 0, 1, 20, 21, 22, 23, 26, 35, 36, 37, 2.0):
        for method, args in [(robot.get_basic_input, ()), (robot.get_basic_io_mode, ()),
                             (robot.set_basic_io_mode, (1,)), (robot.set_basic_output, (0,))]:
            with pytest.raises(MyCobot280DataException):
                method(pin, *args)
    for method, args in [(robot.set_basic_io_mode, (2, 2)), (robot.set_basic_output, (2, -1)),
                         (robot.set_server_port, (32768,)), (robot.set_server_port, (0,)),
                         (robot.set_ssid_pwd, ('网' * 11, '')), (robot.set_ssid_pwd, ('a', 'p' * 65))]:
        with pytest.raises(MyCobot280DataException):
            method(*args)
    assert not link.writes


def test_wifi(client):
    robot, link = client
    ack = bytes.fromhex('FE FE 02 B0 FA')
    link.chunks = [ack]
    assert robot.set_ssid_pwd('a' * 32, 'p' * 64) == 1
    assert link.writes == [ack, b"'" + b'a' * 32 + b"'(" + b'p' * 64 + b')']
    link.chunks = [b'ssid: my ', b'network password: test key\r\n']
    assert robot.get_ssid_pwd() == ('my network', 'test key')
    assert link.writes[-1] == bytes.fromhex('FE FE 02 B1 FA')
    assert robot.set_ssid_pwd('name', 'pw') == -1
    assert robot.get_ssid_pwd() == -1
    for port in (1, 9000, 32767):
        frame = bytes.fromhex('FE FE 04 B2') + port.to_bytes(2, 'big') + b'\xfa'
        link.chunks = [frame]
        assert robot.set_server_port(port) == 1
        assert link.writes[-1] == frame
    link.chunks = [frame]
    assert robot.set_server_port(9000) == -1


def test_versions_motion_and_recovery(client):
    robot, link = client
    with pytest.raises(MyCobot280DataException):
        robot.get_basic_input(1)
    assert not link.writes
    link.chunks = [bytes.fromhex('FE FE 03 C1 0A FA')]
    assert robot.get_basic_version() == 1.0
    for version in (0, 17):
        link.chunks = [bytes([254, 254, 3, 197, version, 250])]
        assert robot.get_basic_modify_version() == version
    link.chunks = [bytes.fromhex('FE FE 0E 20 00 64') + bytes(10) + b'\xfa']
    assert robot.get_angles() == [1, 0, 0, 0, 0, 0]
