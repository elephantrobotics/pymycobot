import logging
import socket

import pytest
from serial import SerialException

from pymycobot import Exoskeleton, ExoskeletonSocket
from pymycobot.error import ExoskeletonDataException


def test_existing_exoskeleton_imports():
    from pymycobot import exoskeleton, exoskeleton_protocol, exoskeletonsocket

    assert exoskeleton.Exoskeleton is Exoskeleton
    assert exoskeletonsocket.ExoskeletonSocket is ExoskeletonSocket
    assert exoskeleton.decode_arm_data is exoskeleton_protocol.decode_arm_data
    assert exoskeleton.CMD_GET_ALL_DATA == exoskeleton_protocol.CMD_GET_ALL_DATA
    assert exoskeletonsocket.hex_to_signed_decimal is exoskeleton.hex_to_signed_decimal


class FakeLink:
    def __init__(self, empty_read):
        self.pending = bytearray()
        self.sent = []
        self.empty_read = empty_read
        self.chunk_size = 2

    def write(self, data):
        self.sent.append(data)

    def read(self, size):
        if not self.pending:
            return self.empty_read()
        size = min(size, self.chunk_size)
        chunk = bytes(self.pending[:size])
        del self.pending[:size]
        return chunk

    def reply(self, command, payload):
        self.pending.extend(bytes((0xFE, 0xFE, len(payload) + 2, command)))
        self.pending.extend(payload)
        self.pending.append(0xFA)


@pytest.fixture(params=["serial", "wifi"])
def connection(request, monkeypatch):
    if request.param == "serial":
        link = FakeLink(lambda: b"")
        monkeypatch.setattr("pymycobot.exoskeleton.serial.Serial", lambda **_: link)
        return Exoskeleton("COM5"), link

    def timeout():
        raise socket.timeout

    link = FakeLink(timeout)
    link.recv = link.read
    link.sendall = link.write
    link.connect = lambda _: None
    link.settimeout = lambda _: None
    monkeypatch.setattr("pymycobot.exoskeletonsocket.socket.socket", lambda *_: link)
    return ExoskeletonSocket(), link


def test_serial_close_and_reopen_preserve_connection_settings(monkeypatch):
    class FakeSerial(FakeLink):
        def __init__(self, port, baudrate, timeout):
            super().__init__(lambda: b"")
            self.settings = (port, baudrate, timeout)
            self.is_open = True

        def open(self):
            if self.is_open:
                raise SerialException("Port is already open")
            self.is_open = True

        def close(self):
            self.is_open = False

        def write(self, data):
            if not self.is_open:
                raise SerialException("Port is closed")
            super().write(data)

    monkeypatch.setattr("pymycobot.exoskeleton.serial.Serial", FakeSerial)
    controller = Exoskeleton("COM5", timeout=0.25)
    link = controller.ser

    assert link.is_open
    assert link.settings == ("COM5", 1000000, 0.25)
    with pytest.raises(SerialException, match="already open"):
        controller.open()
    assert controller.close() is None
    assert not link.is_open
    with pytest.raises(SerialException, match="closed"):
        controller.get_basic_version()
    assert controller.open() is None
    assert controller.ser is link
    assert link.is_open
    assert link.settings == ("COM5", 1000000, 0.25)
    link.reply(0x06, b"\x0b\x00")
    assert controller.get_basic_version() == 1.1
    assert link.sent == [bytes.fromhex("fe fe 02 06 fa")]


def test_wifi_close_and_reopen_create_socket_with_original_settings(monkeypatch):
    sockets = []

    class FakeSocket(FakeLink):
        def __init__(self, family, kind):
            super().__init__(lambda: b"")
            self.socket_type = (family, kind)
            self.closed = False
            self.address = None
            self.timeout = None
            sockets.append(self)

        def connect(self, address):
            self.address = address
            if len(sockets) == 2:
                raise ConnectionRefusedError("Connection refused")

        def settimeout(self, timeout):
            self.timeout = timeout

        def fileno(self):
            return -1 if self.closed else 1

        def close(self):
            self.closed = True

        def sendall(self, data):
            if self.closed:
                raise OSError("Socket is closed")
            self.write(data)

        recv = FakeLink.read

    monkeypatch.setattr("pymycobot.exoskeletonsocket.socket.socket", FakeSocket)
    controller = ExoskeletonSocket(ip="192.0.2.10", port=8000, timeout=0.25)
    first_socket = controller.client
    assert first_socket is sockets[0]
    assert first_socket.address == ("192.0.2.10", 8000)
    assert first_socket.timeout == 0.25
    with pytest.raises(OSError, match="already open"):
        controller.open()
    assert len(sockets) == 1

    assert controller.close() is None
    assert first_socket.closed
    with pytest.raises(ConnectionRefusedError):
        controller.open()
    assert sockets[1].closed
    assert controller.client is first_socket

    assert controller.open() is None
    new_socket = controller.client
    assert new_socket is sockets[2]
    assert new_socket.socket_type == (socket.AF_INET, socket.SOCK_STREAM)
    assert new_socket.address == first_socket.address
    assert new_socket.timeout == first_socket.timeout
    new_socket.reply(0x06, b"\x0b\x00")
    assert controller.get_basic_version() == 1.1
    assert new_socket.sent == [bytes.fromhex("fe fe 02 06 fa")]


def test_default_connection_does_not_log_frames(connection, caplog):
    controller, link = connection
    with caplog.at_level(logging.DEBUG):
        link.reply(0x06, b"\x0b\x00")
        assert controller.get_basic_version() == 1.1
        assert controller.get_basic_version() is None
    assert not any(record.name == type(controller).__module__ for record in caplog.records)


@pytest.fixture
def debug_connection(connection, caplog):
    controller, link = connection
    with caplog.at_level(logging.DEBUG, logger=type(controller).__module__):
        if isinstance(controller, Exoskeleton):
            yield Exoskeleton("COM5", debug=True), link
        else:
            yield ExoskeletonSocket(debug=True), link


def test_debug_logs_complete_frames(debug_connection, caplog):
    controller, link = debug_connection
    link.reply(0x06, b"\x0b\x00")
    assert controller.get_basic_version() == 1.1
    assert caplog.messages == [
        "_write: FE FE 02 06 FA",
        "_read : FE FE 04 06 0B 00 FA",
    ]


@pytest.mark.parametrize("response,raw_frame,reason", [
    ("", None, "read timed out while reading frame header (0/3 bytes)"),
    ("fe fe", "FE FE", "read timed out while reading frame header (2/3 bytes)"),
    ("fe ff 04", "FE FF 04", "invalid frame header"),
    ("fe fe 01", "FE FE 01", "invalid frame length 1"),
    ("fe fe 04 06 0b", "FE FE 04 06 0B", "read timed out while reading frame body (2/4 bytes)"),
    ("fe fe 04 07 0b 00 fa", "FE FE 04 07 0B 00 FA", "unexpected command 0x07 (expected 0x06)"),
    ("fe fe 04 06 0b 00 fb", "FE FE 04 06 0B 00 FB", "invalid frame footer 0xFB"),
])
def test_debug_logs_failed_reads(debug_connection, caplog, response, raw_frame, reason):
    controller, link = debug_connection
    link.pending.extend(bytes.fromhex(response))
    assert controller.get_basic_version() is None
    if raw_frame is not None:
        assert f"_read : {raw_frame}" in caplog.messages
    assert any(reason in message for message in caplog.messages)


def test_debug_distinguishes_socket_eof(debug_connection, caplog):
    controller, link = debug_connection
    link.empty_read = lambda: b""
    assert controller.get_basic_version() is None
    reason = (
        "read timed out"
        if isinstance(controller, Exoskeleton)
        else "peer closed the connection"
    )
    assert any(reason in message for message in caplog.messages)


def test_debug_respects_existing_warning_handler(connection, monkeypatch, capsys):
    controller, link = connection
    root = logging.getLogger()
    warning_handler = logging.StreamHandler()
    warning_handler.setLevel(logging.WARNING)
    monkeypatch.setattr(root, "handlers", [warning_handler])

    if isinstance(controller, Exoskeleton):
        controller = Exoskeleton("COM5", debug=True)
    else:
        controller = ExoskeletonSocket(debug=True)
    link.reply(0x06, b"\x0b\x00")

    assert controller.get_basic_version() == 1.1
    assert "_write:" not in capsys.readouterr().err
    assert root.handlers == [warning_handler]


def test_diagnostics_and_joint_version(connection):
    controller, link = connection
    link.reply(0x09, b"\x02\x00")
    link.reply(0x0A, b"\x02\x01\x00\x01\x00\x01\x00\x01")
    link.reply(0x0B, b"\x02" + bytes.fromhex("20 16 08 28 18 2a fd fa") + bytes(20))
    link.reply(0x0C, b"\x02\x07\x03\x0a")

    assert controller.set_magnetic_diagnostic_enabled(2, 0) == 0
    assert controller.get_magnetic_diagnostic_enabled(2) == [1, 0, 1, 0, 1, 0, 1]
    assert controller.get_magnetic_diagnostic_data(2) == [
        (0x20, 22, 2088), (0x18, 42, 0xFDFA), *([(0, 0, 0)] * 5)
    ]
    assert controller.get_joint_firmware_version(2, 7) == "3.10"
    assert link.sent == [
        bytes.fromhex("fe fe 04 09 02 00 fa"),
        bytes.fromhex("fe fe 03 0a 02 fa"),
        bytes.fromhex("fe fe 03 0b 02 fa"),
        bytes.fromhex("fe fe 04 0c 02 07 fa"),
    ]


def test_magnetic_diagnostics_optional_output_preserves_data(connection, capsys):
    controller, link = connection
    payload = bytes.fromhex("02 33 80 02 e1 08 15 08 34 20 17 08 98") + bytes(16)
    expected = [(0x33, 128, 737), (0x08, 21, 2100), (0x20, 23, 2200)] + [(0, 0, 0)] * 4
    link.reply(0x0B, payload)
    link.reply(0x0B, payload)
    link.reply(0x0B, payload)

    assert controller.get_magnetic_diagnostic_data(2) == expected
    assert controller.get_magnetic_diagnostic_data(2, False) == expected
    assert capsys.readouterr().out == ""
    assert controller.get_magnetic_diagnostic_data(2, True) == expected
    lines = capsys.readouterr().out.splitlines()
    assert lines[:3] == [
        "右臂 J1：检测到磁铁，固件标记磁场偏弱（AGC=128，磁力值=737）",
        "右臂 J2：未检测到磁铁，固件标记磁场偏强（AGC=21，磁力值=2100）",
        "右臂 J3：检测到磁铁，固件未标记磁场偏弱或偏强（AGC=23，磁力值=2200）",
    ]
    assert lines[3:] == [f"右臂 J{joint}：无有效诊断数据" for joint in range(4, 8)]
    assert link.sent == [bytes.fromhex("fe fe 03 0b 02 fa")] * 3


def test_magnetic_diagnostics_optional_output_reports_missing_reply(connection, capsys):
    controller, _ = connection

    assert controller.get_magnetic_diagnostic_data(1, output=True) is None
    assert capsys.readouterr().out.splitlines() == [
        "左臂：无有效诊断数据（未收到有效回包）"
    ]


@pytest.mark.parametrize("output", [None, 0, 1, "True", print, [].append])
def test_magnetic_diagnostics_rejects_non_boolean_before_sending(connection, output):
    controller, link = connection

    with pytest.raises(ExoskeletonDataException) as exc:
        controller.get_magnetic_diagnostic_data(2, output=output)
    assert str(exc.value) == (
        f"{type(controller).__name__}: output must be a bool (True or False), "
        f"got {type(output).__name__}"
    )
    assert link.sent == []


@pytest.mark.parametrize("command,payload,args,version,patch", [
    (0x06, b"\x0a", (), 1.0, None),
    (0x06, b"\x0b\x00", (), 1.1, 0),
    (0x06, b"\x0b\x02", (), 1.1, 2),
    (0x07, b"\x02\x0a", (2,), 1.0, None),
    (0x07, b"\x01\x0b\x00", (1,), 1.1, 0),
    (0x07, b"\x02\x0b\x02", (2,), 1.1, 2),
])
def test_version_compatibility(connection, command, payload, args, version, patch):
    controller, link = connection
    if command == 0x06:
        query = controller.get_basic_version
        query_patch = controller.get_basic_patch_version
    else:
        query = controller.get_atom_version
        query_patch = controller.get_atom_patch_version
    link.reply(command, payload)
    link.reply(command, payload)
    result = query(*args)
    assert isinstance(result, float)
    assert result == version
    assert query_patch(*args) == patch
    assert link.sent == [
        bytes((0xFE, 0xFE, 2 + len(args), command, *args, 0xFA))
    ] * 2


@pytest.mark.parametrize("with_coordinates", [False, True])
def test_get_all_data_preserves_layout(connection, with_coordinates):
    controller, link = connection
    left = bytes.fromhex("08 00") * 7 + bytes.fromhex("09 12 34")
    right = bytes.fromhex("04 00") * 7 + bytes.fromhex("06 56 78")
    expected_left = [0] * 7 + [1, 1, 0, 0, 0x12, 0x34]
    expected_right = [-90.0] * 7 + [0, 0, 1, 1, 0x56, 0x78]
    coordinates = b""
    if with_coordinates:
        coordinates = bytes.fromhex("ff f6") * 6 + bytes.fromhex("00 0f") * 6
        expected_left.extend([-1.0] * 6)
        expected_right.extend([1.5] * 6)
    link.reply(0x01, left + right + coordinates)

    assert controller.get_all_data() == [expected_left, expected_right]
    assert link.sent == [bytes.fromhex("fe fe 02 01 fa")]


def test_existing_arm_and_joint_queries(connection):
    controller, link = connection
    link.reply(0x02, bytes.fromhex("08 00") * 7 + bytes.fromhex("05 10 20")
               + bytes.fromhex("ff f6") * 6)
    link.reply(0x03, bytes.fromhex("0c 00"))

    assert controller.get_arm_data(1) == [0] * 7 + [0, 1, 1, 0, 16, 32] + [-1.0] * 6
    assert controller.get_joint_data(2, 7) == 90.0
    assert link.sent == [
        bytes.fromhex("fe fe 03 02 01 fa"),
        bytes.fromhex("fe fe 04 03 02 07 fa"),
    ]


@pytest.mark.parametrize("method,args,message", [
    ("set_magnetic_diagnostic_enabled", (1, 2), "enabled must be 0 or 1, got 2"),
    ("get_magnetic_diagnostic_enabled", (0,), "arm must be an integer 1 or 2, got 0"),
    ("get_magnetic_diagnostic_data", (3,), "arm must be an integer 1 or 2, got 3"),
    ("get_joint_firmware_version", (1, 8), "joint_id must be an integer from 1 to 7, got 8"),
    ("get_arm_data", (0,), "arm must be 1 or 2, got 0"),
    ("get_joint_data", (1, 8), "id must be from 1 to 7, got 8"),
])
def test_invalid_parameters_are_not_sent(connection, method, args, message):
    controller, link = connection
    with pytest.raises(ExoskeletonDataException) as exc:
        getattr(controller, method)(*args)
    assert isinstance(exc.value, ValueError)
    assert str(exc.value) == f"{type(controller).__name__}: {message}"
    assert link.sent == []


def test_preserves_legacy_and_strict_validation(connection):
    controller, link = connection

    with pytest.raises(TypeError):
        controller.get_arm_data(1.0)
    with pytest.raises(ExoskeletonDataException, match=r"arm .* got 1\.0"):
        controller.get_atom_version(1.0)
    with pytest.raises(ExoskeletonDataException, match="arm must be 1 or 2, got 3"):
        controller.get_joint_data(3, None)
    with pytest.raises(TypeError):
        controller.get_joint_data(1, None)
    with pytest.raises(ExoskeletonDataException, match="joint_id .* got True"):
        controller.get_joint_firmware_version(1, True)
    assert link.sent == []

    link.reply(0x09, b"\x01\x01")
    assert controller.set_magnetic_diagnostic_enabled(1, True) == 1
    assert link.sent == [bytes.fromhex("fe fe 04 09 01 01 fa")]


@pytest.mark.parametrize("response", [
    "",
    "00 00 00",
    "80 00 00",
    "fe fe",
    "fe ff 06 0c 02 07 03 0a fa",
    "fe fe 01",
    "fe fe 06 0c 02",
    "fe fe 06 0b 02 07 03 0a fa",
    "fe fe 06 0c 02 07 03 0a fb",
    "fe fe 05 0c 02 07 03 fa",
    "fe fe 06 0c 01 07 03 0a fa",
    "fe fe 06 0c 02 06 03 0a fa",
    "fe fe 06 0c 02 07 00 00 fa",
])
def test_joint_firmware_version_read_failure(connection, response):
    controller, link = connection
    link.pending.extend(bytes.fromhex(response))
    assert controller.get_joint_firmware_version(2, 7) == -1


@pytest.mark.parametrize("version_bytes,expected", [
    ("03 09", "3.9"),
    ("03 00", "3.0"),
    ("00 09", "0.9"),
])
def test_joint_firmware_version_preserves_valid_versions(
    connection, version_bytes, expected
):
    controller, link = connection
    link.reply(0x0C, b"\x02\x06" + bytes.fromhex(version_bytes))
    assert controller.get_joint_firmware_version(2, 6) == expected


@pytest.mark.parametrize("method, args, command, request_frame", [
    ("set_zero", (2, 7), "04", "fe fe 04 04 02 07 fa"),
    ("set_color", (2, 255, 0, 0), "05", "fe fe 06 05 02 ff 00 00 fa"),
    ("set_atom_matrix", (2,), "08", "fe fe 03 08 02 fa"),
])
@pytest.mark.parametrize("reply, expected", [
    ("fe fe 03 {command} 01 fa", 1),
    ("", None),
    ("fe fe 03 {command} 01 fb", None),
    ("fe fe 03 {command} 00 fa", None),
    ("fe fe 04 {command} 01 01 fa", None),
])
def test_settings_return_integer_ack_or_none(
    connection, method, args, command, request_frame, reply, expected
):
    controller, link = connection
    link.pending.extend(bytes.fromhex(reply.format(command=command)))

    result = getattr(controller, method)(*args)
    assert result == expected
    if expected is not None:
        assert type(result) is int
    assert link.sent == [bytes.fromhex(request_frame)]


def test_invalid_version_replies(connection):
    controller, link = connection
    link.reply(0x07, b"\x01\x0b\x00")
    link.reply(0x07, b"\x01\x0b\x00")
    link.reply(0x06, b"\x0b\x00\x00")
    assert controller.get_atom_version(2) is None
    assert controller.get_atom_patch_version(2) is None
    assert controller.get_basic_patch_version() is None
    assert controller.get_basic_version() is None
