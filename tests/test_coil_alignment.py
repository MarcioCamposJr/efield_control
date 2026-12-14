from unittest.mock import Mock

import pytest

from efield_control import cli
from efield_control.domain import Pose
from efield_control.drivers.simulated import SimulatedRobot


@pytest.mark.parametrize("kind, settings, angles", [
    ("elfin", "", (0, 0, 0)),
    ("dobot", "[coil_alignment]\nrx_deg = -5\nry_deg = 2.5\nrz_deg = 30", (-5, 2.5, 30)),
])
def test_alignment_preserves_tcp_xyz(tmp_path, monkeypatch, kind, settings, angles):
    config = tmp_path / "experiment.toml"
    config.write_text(settings, encoding="utf-8")
    monkeypatch.setenv("EFIELD_ROBOT_TYPE", kind)
    monkeypatch.setenv("EFIELD_ROBOT_HOST", "robot.test")
    monkeypatch.setattr("socket.socket", Mock(side_effect=AssertionError("Unexpected connection")))
    robot = Mock(wraps=SimulatedRobot(Pose(10, -20, 30, 7, 8, 9)))
    adapter = "ElfinRobotAdapter" if kind == "elfin" else "DobotRobotAdapter"
    monkeypatch.setattr(cli, adapter, Mock(return_value=robot))
    for device in ("_acquisition", "_serial_if_requested", "_mtms_if_requested"):
        monkeypatch.setattr(cli, device, Mock(side_effect=AssertionError(device)))

    assert cli.main(["--config", str(config), "align-coil", "--confirm-hardware", "MOVE_ONLY"]) == 0
    robot.move_to.assert_called_once_with(Pose(10, -20, 30, *angles))
    robot.disconnect.assert_called_once()


def test_alignment_requires_motion_only_confirmation(monkeypatch):
    monkeypatch.setattr(cli, "_robot", Mock(side_effect=AssertionError("Unexpected robot access")))
    for options in ([], ["--confirm-hardware", "MOVE_AND_FIRE"]):
        with pytest.raises(SystemExit, match="--confirm-hardware MOVE_ONLY"):
            cli.main(["align-coil", *options])


@pytest.mark.parametrize("angle", ["nan", "inf", "true", '"30"'])
def test_invalid_alignment_blocked_before_robot_access(tmp_path, monkeypatch, angle):
    config = tmp_path / "experiment.toml"
    config.write_text(f"[coil_alignment]\nrz_deg = {angle}", encoding="utf-8")
    monkeypatch.setattr(cli, "_robot", Mock(side_effect=AssertionError("Unexpected robot access")))
    with pytest.raises(ValueError, match="finite"):
        cli.main(["--config", str(config), "align-coil", "--confirm-hardware", "MOVE_ONLY"])


def test_alignment_disconnects_on_motion_failure(monkeypatch):
    robot = Mock(wraps=SimulatedRobot(Pose(10, 20, 30, 1, 2, 3)))
    robot.move_to.side_effect = TimeoutError
    monkeypatch.setattr(cli, "_robot", Mock(return_value=robot))
    with pytest.raises(TimeoutError):
        cli.main(["align-coil", "--confirm-hardware", "MOVE_ONLY"])
    robot.disconnect.assert_called_once()
