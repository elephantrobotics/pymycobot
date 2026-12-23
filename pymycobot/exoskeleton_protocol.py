"""Shared wire protocol for the S570 exoskeleton."""

import socket


_HEADER = b"\xfe\xfe"
_FOOTER = 0xFA

CMD_GET_ALL_DATA = 0x01
CMD_GET_ARM_DATA = 0x02
CMD_GET_JOINT_DATA = 0x03
CMD_SET_ZERO = 0x04
CMD_SET_COLOR = 0x05
CMD_GET_BASIC_VERSION = 0x06
CMD_GET_ATOM_VERSION = 0x07
CMD_SET_ATOM_MATRIX = 0x08
CMD_SET_MAGNETIC_DIAGNOSTIC_ENABLED = 0x09
CMD_GET_MAGNETIC_DIAGNOSTIC_ENABLED = 0x0A
CMD_GET_MAGNETIC_DIAGNOSTIC_DATA = 0x0B
CMD_GET_JOINT_FIRMWARE_VERSION = 0x0C


def hex_to_signed_decimal(hex_str, bits=16):
    value = int(hex_str, 16)
    if value >= 2 ** (bits - 1):
        value -= 2 ** bits
    return value


def _read_exactly(read, size, empty_read_reason):
    data = bytearray()
    while len(data) < size:
        try:
            chunk = read(size - len(data))
        except socket.timeout:
            return bytes(data), "read timed out"
        if not chunk:
            return bytes(data), empty_read_reason
        data.extend(chunk)
    return bytes(data), None


def _angle(data):
    encoder = int.from_bytes(data, "big")
    if encoder == 2048:
        return 0
    return round(180 * (encoder - 2048) / 2048, 2)


def _arm_data(data):
    values = [_angle(data[i:i + 2]) for i in range(0, 14, 2)]
    buttons = data[14]
    values.extend((buttons >> bit) & 1 for bit in (3, 0, 2, 1))
    values.extend(data[15:17])
    return values


def _coordinates(data):
    return [
        round(int.from_bytes(data[i:i + 2], "big", signed=True) / 10, 2)
        for i in range(0, len(data), 2)
    ]


def build_frame(command, parameters):
    """Build a request frame for a Basic command."""
    return _HEADER + bytes((len(parameters) + 2, command, *parameters, _FOOTER))


def format_frame(frame):
    """Format bytes as space-separated hexadecimal values for debug logs."""
    return " ".join(f"{byte:02X}" for byte in frame)


def read_response(read, command, *, logger=None, empty_read_reason="read timed out"):
    """Read and validate a response frame, then return its payload."""
    header, reason = _read_exactly(read, 3, empty_read_reason)
    body = b""
    if reason is not None:
        reason = f"{reason} while reading frame header ({len(header)}/3 bytes)"
    elif header[:2] != _HEADER:
        reason = "invalid frame header (expected FE FE)"
    elif header[2] < 2:
        reason = f"invalid frame length {header[2]} (minimum 2)"
    else:
        body, reason = _read_exactly(read, header[2], empty_read_reason)
        if reason is not None:
            reason = (
                f"{reason} while reading frame body ({len(body)}/{header[2]} bytes)"
            )
        elif body[0] != command:
            reason = (
                f"unexpected command 0x{body[0]:02X} (expected 0x{command:02X})"
            )
        elif body[-1] != _FOOTER:
            reason = f"invalid frame footer 0x{body[-1]:02X} (expected FA)"

    if logger is not None:
        if header or body:
            logger.debug("_read : %s", format_frame(header + body))
        if reason is not None:
            logger.debug("_read : command 0x%02X: %s", command, reason)
    return body[1:-1] if reason is None else None


def decode_all_data(data):
    """Decode both arms from a Basic data response."""
    if data is None or len(data) not in (34, 58):
        return None
    left = _arm_data(data[:17])
    right = _arm_data(data[17:34])
    if len(data) == 58:
        left.extend(_coordinates(data[34:46]))
        right.extend(_coordinates(data[46:58]))
    return [left, right]


def decode_arm_data(data):
    """Decode one arm from a Basic data response."""
    if data is None or len(data) not in (17, 29):
        return None
    return _arm_data(data) + _coordinates(data[17:])


def decode_joint_data(data):
    """Decode the encoder payload as a joint angle in degrees."""
    if data is None or len(data) != 2:
        return None
    return _angle(data)


def decode_ack(data):
    """Return an acknowledgment payload as a hexadecimal string."""
    return None if data is None else data.hex()


def decode_version(data, *, patch=False):
    """Decode the Basic major/minor version or its patch number."""
    if data is None or len(data) not in (1, 2):
        return None
    if patch:
        return data[1] if len(data) == 2 else None
    return data[0] / 10


def decode_atom_version(data, arm, *, patch=False):
    """Validate the Atom arm identifier and decode its version field."""
    if data is None or len(data) not in (2, 3) or data[0] != arm:
        return None
    return decode_version(data[1:], patch=patch)


def decode_diagnostic_ack(data, arm):
    """Decode the acknowledged magnetic diagnostic switch value."""
    if data is None or len(data) != 2 or data[0] != arm or data[1] not in (0, 1):
        return None
    return data[1]


def decode_diagnostic_switches(data, arm):
    """Decode the seven reported magnetic diagnostic switches."""
    if data is None or len(data) != 8 or data[0] != arm:
        return None
    return list(data[1:])


def decode_diagnostic_data(data, arm):
    """Decode magnetic status, AGC and magnitude in joint order."""
    if data is None or len(data) != 29 or data[0] != arm:
        return None
    return [
        (data[i], data[i + 1], int.from_bytes(data[i + 2:i + 4], "big"))
        for i in range(1, 29, 4)
    ]


def format_magnetic_diagnostic_lines(arm, data):
    """Yield Chinese diagnostic messages for a decoded arm response."""
    arm_name = "左臂" if arm == 1 else "右臂"
    if data is None:
        yield f"{arm_name}：无有效诊断数据（未收到有效回包）"
        return

    for joint_id, (status, agc, magnitude) in enumerate(data, start=1):
        joint = f"{arm_name} J{joint_id}"
        if (status, agc, magnitude) == (0, 0, 0):
            yield f"{joint}：无有效诊断数据"
            continue

        magnet = "检测到磁铁" if status & 0x20 else "未检测到磁铁"
        field_flags = [
            label
            for mask, label in ((0x10, "磁场偏弱"), (0x08, "磁场偏强"))
            if status & mask
        ]
        field = (
            "固件标记" + "、".join(field_flags)
            if field_flags
            else "固件未标记磁场偏弱或偏强"
        )
        yield f"{joint}：{magnet}，{field}（AGC={agc}，磁力值={magnitude}）"


def decode_joint_firmware_version(data, arm, joint_id):
    """Decode the GD32 version or return -1 when the read fails."""
    if data is None or len(data) != 4 or data[:2] != bytes((arm, joint_id)):
        return -1
    if data[2:] == b"\x00\x00":
        return -1
    return "{}.{}".format(data[2], data[3])
