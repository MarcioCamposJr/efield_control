from unittest.mock import Mock, call

import pytest

from efield_control import cli, stage_check


COMMAND = ["check-stage", "--confirm-hardware", "MOVE_ONLY"]


@pytest.fixture
def serial(monkeypatch):
    monkeypatch.setenv("EFIELD_STAGE_SERIAL_PORT", "test-port")
    factory = Mock()
    monkeypatch.setattr(stage_check, "SerialMotorController", factory)
    monkeypatch.setattr("socket.socket", Mock(side_effect=AssertionError("Unexpected network access")))
    return factory


def respond(monkeypatch, answers):
    monkeypatch.setattr("builtins.input", Mock(side_effect=answers.split()))


@pytest.mark.parametrize("base,inclination,radial,negative,positive,message", [
    (1, 2, "base", (75, 92), (105, 92), "motor roles appear reversed"),
    (2, 1, "inclination", (90, 77), (90, 107), "axis order matches"),
])
def test_guided_check(monkeypatch, serial, capsys, base, inclination, radial, negative, positive, message):
    respond(monkeypatch, f"YES YES 1 YES x {base} YES 1 YES {inclination} YES 1 "
                         "YES 1 YES 1 YES 2 YES 2 YES YES 1")
    assert cli.main(COMMAND) == 0
    center = call.move_to(90, 92)
    assert serial.return_value.method_calls == [
        call.ping(), center, call.move_to(105, 92), center, call.move_to(90, 107), center,
        call.move_to(*negative), center, call.move_to(*positive), call.move_to(105, 107),
        call.move_to(*positive), center, call.close(),
    ]
    output = capsys.readouterr().out
    assert f"Likely radial axis = {radial}" in output
    assert "Findings based on your observations" in output
    assert message in output
    assert 'ch1_axis = "azimuth"' in output
    assert "Clockwise rotation" in output


@pytest.mark.parametrize("answers,moves,diagnosis", [
    ("YES YES 2", 1, "off center at zero"),
    ("YES YES 1 YES 4", 2, "base motor"),
    ("YES YES 1 YES 1 YES 2", 3, "Return to center unconfirmed"),
    ("YES YES 1 YES 1 YES 1 YES 1 YES 1", 5, "Both commands moved"),
    ("YES YES 1 YES 1 YES 1 YES 2 YES 1 YES 5", 6, "negative direction"),
    ("YES YES 1 YES 1 YES 1 YES 2 YES 1 YES 1 YES 1 YES 3 YES 5", 9, "away from the pole"),
    ("YES YES 1 YES 3 YES 1 YES 1 YES 1 YES 1 YES 1 YES 4 YES 4 YES YES 1", 11, "inconclusive"),
])
def test_no_axis_conclusion_on_uncertain_evidence(monkeypatch, serial, capsys, answers, moves, diagnosis):
    respond(monkeypatch, answers)
    assert cli.main(COMMAND) == 0
    output = capsys.readouterr().out
    assert diagnosis in output and "Likely radial axis" not in output
    assert serial.return_value.move_to.call_count == moves
    serial.return_value.close.assert_called_once()


def test_no_connection_before_authorization_and_path_validation(monkeypatch, serial, tmp_path):
    for args in (["check-stage"], ["check-stage", "--confirm-hardware", "MOVE_AND_FIRE"]):
        with pytest.raises(SystemExit, match="MOVE_ONLY"):
            cli.main(args)
    respond(monkeypatch, "q")
    assert cli.main(COMMAND) == 130
    calibration = tmp_path / "stage.toml"
    calibration.write_text("[base]\ncenter_command_deg=90\n[inclination]\ncenter_command_deg=10\n")
    assert cli.main(["--angular-calibration", str(calibration), *COMMAND]) == 1
    serial.assert_not_called()


@pytest.mark.parametrize("stop", ["q", EOFError(), KeyboardInterrupt()])
def test_cancel_does_not_move_again(monkeypatch, serial, stop):
    monkeypatch.setattr("builtins.input", Mock(side_effect=["YES", "YES", "1", "YES", stop]))
    assert cli.main(COMMAND) == 130
    assert serial.return_value.move_to.call_count == 2
    serial.return_value.close.assert_called_once()


def test_no_retry_or_recenter_on_timeout(monkeypatch, serial):
    respond(monkeypatch, "YES YES")
    serial.return_value.move_to.side_effect = TimeoutError("MOVED")
    assert cli.main(COMMAND) == 1
    serial.return_value.move_to.assert_called_once()
    serial.return_value.close.assert_called_once()
