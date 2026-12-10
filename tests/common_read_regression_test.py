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
