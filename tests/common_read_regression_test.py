import pytest
import serial

from pymycobot.common import ProtocolCode, read, write


class FakeSerial:
    def __init__(self, responses):
        self._responses = iter(responses)

    def read(self):
        return next(self._responses, b"")


class FakeLogger:
    def __init__(self):
        self.errors = []

    def debug(self, _message):
        pass

    def error(self, message):
        self.errors.append(message)


class FakeReader:
    def __init__(self, responses):
        self._serial_port = FakeSerial(responses)
        self.log = FakeLogger()


def test_read_ignores_empty_byte_after_partial_header():
    reader = FakeReader([b"\xfe", b"\xfe", b""])

    assert read(reader, ProtocolCode.IS_IN_POSITION, timeout=0.001) == b""


def test_read_returns_complete_frame():
    reader = FakeReader([b"\xfe", b"\xfe", b"\x03", b"\x2a", b"\x00", b"\xfa"])

    assert read(reader, ProtocolCode.IS_IN_POSITION, timeout=0.001) == (
        b"\xfe\xfe\x03\x2a\x00\xfa"
    )


class FailingSerial:
    def isOpen(self):
        return True

    def write(self, _command):
        raise serial.SerialException("connection lost")


class FakeWriter:
    def __init__(self):
        self._serial_port = FailingSerial()
        self.log = FakeLogger()


def test_write_propagates_serial_exception_after_logging():
    writer = FakeWriter()

    with pytest.raises(serial.SerialException, match="connection lost"):
        write(writer, [0xFE, 0xFE, 0x02, 0x10, 0xFA])

    assert writer.log.errors == ["Serial port error: connection lost"]


class RecordingLogger:
    def __init__(self):
        self.debugs = []

    def debug(self, message):
        self.debugs.append(message)

    def error(self, _message):
        pass


class FakeSsidSerial:
    def __init__(self, reply):
        self._reply = reply

    def inWaiting(self):
        return len(self._reply)

    def read(self, size=1):
        chunk = self._reply[:size]
        self._reply = self._reply[size:]
        return chunk


class FakeSsidReader:
    def __init__(self, reply):
        self._serial_port = FakeSsidSerial(reply)
        self.log = RecordingLogger()


def test_serial_get_ssid_pwd_logs_read_bytes():
    reply = b"ssid: ElephantWiFi-AP password: Aria6666"
    reader = FakeSsidReader(reply)

    assert read(reader, ProtocolCode.GET_SSID_PWD) == reply
    assert reader.log.debugs == [
        "_read : 73 73 69 64 3A 20 45 6C 65 70 68 61 6E 74 57 69 46 69 2D 41 50 20 70 61 73 73 77 6F 72 64 3A 20 41 72 69 61 36 36 36 36 "
    ]


def test_serial_get_ssid_pwd_logs_empty_read():
    reader = FakeSsidReader(b"")

    assert read(reader, ProtocolCode.GET_SSID_PWD) == b""
    assert reader.log.debugs == ["_read : "]
