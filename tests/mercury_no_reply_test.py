import pytest

from pymycobot.close_loop import CloseLoop
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket
from pymycobot.mercury_arms_socket import MercuryArmsSocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket, MercuryArmsSocket])
@pytest.mark.parametrize("method", ["get_angles", "get_coords", "set_fresh_mode", "get_tool_config"])
def test_no_reply_returns_minus_one(monkeypatch, robot_class, method):
    robot = object.__new__(robot_class)
    monkeypatch.setattr(CloseLoop, "_mesg", lambda *args, **kwargs: None)
    args = (1,) if method == "set_fresh_mode" else ()
    assert getattr(robot, method)(*args) == -1


@pytest.mark.parametrize("method", ["get_tool_config", "get_serial_baud"])
def test_invalid_payload_returns_minus_one(monkeypatch, method):
    robot = object.__new__(Mercury)
    monkeypatch.setattr(CloseLoop, "_mesg", lambda *args, **kwargs: (b"\x01\x02", 2))
    assert getattr(robot, method)() == -1
