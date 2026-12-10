import logging
import pytest

from pymycobot.close_loop import CloseLoop
from pymycobot.common import ProtocolCode
from pymycobot.mercury import Mercury
from pymycobot.mercurysocket import MercurySocket


@pytest.mark.parametrize("robot_class", [Mercury, MercurySocket])
@pytest.mark.parametrize("language", ["zh_CN", "en_US"])
def test_status_descriptions_preserve_return(monkeypatch, capsys, robot_class, language):
    robot = object.__new__(robot_class)
    robot.language = language
    robot.log = logging.getLogger("mercury_status_test")
    payload = bytes([1, 1, 0, 0, 0, 0, 0, 0, 1] + [0, 2] + [0, 0] * 6 + [0x02, 0] + [0, 0] * 6)
    monkeypatch.setattr(CloseLoop, "_mesg", lambda self, genre, *args, **kwargs: (payload, len(payload)))
    result = robot.get_robot_status()
    assert result[:9] == [1, 1, 0, 0, 0, 0, 0, 0, 1]
    assert result[9] == [1]
    assert result[16] == [9]
    output = capsys.readouterr().out
    assert ("碰撞" if language == "zh_CN" else "collision") in output
    assert ("运动" if language == "zh_CN" else "moving") in output
    assert ("关节7超限" if language == "zh_CN" else "Joint 7 limit exceeded") in output
    assert ("短路" if language == "zh_CN" else "Short circuit") in output
    assert ("未知错误位" if language == "zh_CN" else "Unknown error bit") in output


def test_normal_status_is_quiet(monkeypatch, capsys):
    robot = object.__new__(Mercury)
    robot.language = "zh_CN"
    robot.log = logging.getLogger("mercury_status_test")
    monkeypatch.setattr(CloseLoop, "_mesg", lambda self, genre, *args, **kwargs: (bytes(37), 37))
    assert robot.get_robot_status() == [0] * 23
    assert capsys.readouterr().out == ""


def test_status_reaches_file_and_console_once(tmp_path, capsys):
    robot = object.__new__(Mercury)
    robot.language = "zh_CN"
    logger = logging.Logger("mercury_status_file_test", logging.INFO)
    filename = tmp_path / "status.log"
    file_handler = logging.FileHandler(filename, encoding="utf-8")
    console_handler = logging.StreamHandler()
    logger.addHandler(file_handler)
    logger.addHandler(console_handler)
    robot.log = logger
    try:
        robot._describe_robot_status([1] + [0] * 22)
    finally:
        file_handler.close()
        console_handler.close()
    assert filename.read_text(encoding="utf-8").count("机器人发生碰撞检测") == 1
    captured = capsys.readouterr()
    assert (captured.out + captured.err).count("机器人发生碰撞检测") == 1
