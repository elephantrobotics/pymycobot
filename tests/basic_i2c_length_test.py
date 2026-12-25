import pytest

from pymycobot.error import MechArmDataException, MyCobot280DataException
from .mecharm270_i2c_test import make_serial_robot as mecharm_serial
from .mecharmsocket_i2c_test import make_socket_robot as mecharm_socket
from .mycobot280_i2c_test import make_serial_robot as mycobot_serial
from .mycobot280socket_i2c_test import make_socket_robot as mycobot_socket


@pytest.mark.parametrize("make_robot", [mycobot_serial, mycobot_socket, mecharm_serial, mecharm_socket])
@pytest.mark.parametrize("size", [21, 28, 32])
def test_i2c_long_read_and_write(monkeypatch, make_robot, size):
    payload = [0xFA, 0xFE, 0xFF] + list(range(size - 3))
    read_request = bytes([0xFE, 0xFE, 7, 0xC4, 0, 0x50, 0x01, 0x23, size, 0xFA])
    write_request = bytes([0xFE, 0xFE, 7 + size, 0xC4, 1, 0x50, 0x01, 0x23, size, *payload, 0xFA])
    robot, link = make_robot(monkeypatch, {
        read_request: bytes([0xFE, 0xFE, 3 + size, 0xC4, 1, *payload, 0xFA]),
        write_request: bytes.fromhex("FE FE 03 C4 01 FA"),
    })

    assert robot.get_i2c_data(0x50, 0x0123, size) == payload
    assert robot.set_i2c_data(0x50, 0x0123, payload) == 1
    assert link.writes == [read_request, write_request]


@pytest.mark.parametrize("make_robot, error", [
    (mycobot_serial, MyCobot280DataException),
    (mycobot_socket, MyCobot280DataException),
    (mecharm_serial, MechArmDataException),
    (mecharm_socket, MechArmDataException),
])
@pytest.mark.parametrize("size", [0, 33])
def test_i2c_rejects_invalid_length_before_sending(monkeypatch, make_robot, error, size):
    robot, link = make_robot(monkeypatch, {})

    with pytest.raises(error, match="1 ~ 32"):
        robot.get_i2c_data(0x50, 0x10, size)
    with pytest.raises(error, match="1 ~ 32"):
        robot.set_i2c_data(0x50, 0x10, [0] * size)
    assert link.writes == []


@pytest.mark.parametrize("make_robot", [mycobot_serial, mycobot_socket, mecharm_serial, mecharm_socket])
def test_i2c_rejects_short_payload_for_32_byte_read(monkeypatch, make_robot):
    request = bytes.fromhex("FE FE 07 C4 00 50 00 10 20 FA")
    reply = bytes.fromhex("FE FE 22 C4 01") + bytes(31) + b"\xfa"
    robot, link = make_robot(monkeypatch, {request: reply})

    assert robot.get_i2c_data(0x50, 0x10, 32) == -1
    assert link.writes == [request]
