"""Guided mechanical inspection of the two Arduino axes, without pulses."""

from contextlib import closing

from .calibration import CalibratedAngularPositioner
from .configuration import ProjectConfig
from .drivers.serial_controller import SerialMotorController


ANGLE = 15
ZERO = (0, 0)
BASE = (ANGLE, 0)
INCLINATION = (0, ANGLE)
ARC = (ANGLE, ANGLE)


def _choose(question, *options):
    print(f"\n{question}")
    for number, option in enumerate(options, 1):
        print(f"  {number}  {option}")
    while True:
        answer = input("Enter a number or Q to quit > ").strip().lower()
        if answer == "q":
            raise KeyboardInterrupt
        if answer in map(str, range(1, len(options) + 1)):
            return int(answer)
        print("Please choose one of the numbers above.")


def _confirm(action):
    if input(f"{action} Type YES to continue > ").strip().upper() != "YES":
        raise KeyboardInterrupt


def _inspect(stage: CalibratedAngularPositioner, ch1_axis: str) -> list[str]:
    def move(point):
        base, inclination = point
        a, b = stage.calibration.commands_for(*point)
        _confirm(f"\nMove to base {base}° and inclination {inclination}° "
                 f"(servo commands {a:g}° and {b:g}°)?")
        stage.move_to(*point)

    def returned():
        move(ZERO)
        return _choose("Did the probe tip return to the center mark?",
                       "Yes", "No", "I couldn't tell") == 1

    move(ZERO)
    center = _choose("Is the probe tip at the pole of the sphere (the physical center mark)?",
                     "Yes", "The tip is off center", "I have no center mark")
    if center != 1:
        return ["The tip is off center at zero. Check the mount and center_command_deg in angular_stage.toml."
                if center == 2 else "Mark the physical pole before identifying the axes.",
                "The axis check is inconclusive until you confirm the center."]

    drift = "Return to center unconfirmed. Check for backlash, loose mounts and repeatability at zero."
    observations = []
    for axis, point in (("base", BASE), ("inclination", INCLINATION)):
        print(f"\nWatch the probe tip and a mark on the support while only {axis} changes.")
        move(point)
        observed = _choose(f"What happened when {axis} increased?",
                           "The tip moved away from the pole",
                           "The tip stayed at the pole and the support rotated",
                           "The tip stayed at the pole, but I couldn't see whether the support rotated",
                           "The motor did not respond or stalled",
                           "I saw a different movement or couldn't tell")
        if observed == 4:
            return [f"Check the {axis} motor, its connection and any obstructions before trying again."]
        observations.append(observed)
        if not returned():
            return [drift]

    if observations == [1, 1]:
        return ["Both commands moved the tip away from the pole. Check the zero position, the distance "
                "from the tip to the rotation axis and the arm geometry before swapping axes."]
    if observations.count(1) != 1 or 5 in observations:
        return ["Axis identification is inconclusive. Mark the support and repeat while watching from above."]

    swapped = observations[0] == 1
    radial, azimuth = ("base", "inclination") if swapped else ("inclination", "base")
    point = BASE if swapped else INCLINATION
    print(f"\nCompare the negative {radial} movement with the earlier positive movement.")
    move((-point[0], -point[1]))
    symmetry = _choose("Did the tip move the same distance from the pole on the opposite side?",
                       "Yes", "Opposite side, different distance", "It did not reach the opposite side",
                       "I couldn't compare the two movements", "The motor did not respond or stalled")
    if symmetry == 5:
        return [f"Check the {radial} motor in the negative direction. The position is uncertain."]
    if not returned():
        return [drift]
    if symmetry == 3:
        return [f"The {radial} movement was inconsistent with a radial axis. Check zero and motor operation."]

    print(f"\nThe next move takes the tip away from the pole using {radial}. Then only {azimuth} changes.")
    move(point)
    sensor = _choose("From above, how does the CH1 sensing axis line up with the line from pole to tip?",
                     "Parallel", "Perpendicular", "At an oblique angle", "I can't identify CH1")
    move(ARC)
    arc = _choose("From above, did the tip follow an arc at a constant distance from the pole?",
                  "Yes, counterclockwise", "Yes, clockwise", "The distance changed", "I saw no arc",
                  "The motor did not respond or stalled")
    if arc == 5:
        return [f"Check the {azimuth} motor away from the pole. The position is uncertain."]
    move(point)
    back = returned()

    findings = []
    if not back:
        findings.append(drift)
    if symmetry == 2:
        findings.append(f"Unequal travel on {radial}. Measure the zero offset and backlash before adjusting scale.")
    if symmetry == 4:
        findings.append("Symmetry of radial travel remains unconfirmed.")
    if arc > 2 or not back:
        findings.append(f"The azimuth check for {azimuth} is inconclusive. Check the rotation axis and mount.")
        return findings

    findings.append(f"Likely radial axis = {radial}. Likely azimuth axis = {azimuth}.")
    if swapped:
        findings.append("The motor roles appear reversed relative to the current projection. "
                        "Review the angle order when calculating XYZ positions and vectors.")
    else:
        findings.append("The axis order matches the current projection.")
    if arc == 2:
        findings.append(f"Clockwise rotation. If +Z points toward you, check the sign of {azimuth} "
                        "in the XYZ transformation.")
    if sensor in (1, 2):
        axis = "inclination" if sensor == 1 else "azimuth"
        if axis == ch1_axis:
            findings.append(f'The observed CH1 orientation matches ch1_axis = "{axis}".')
        else:
            findings.append(f'After confirming the geometry, review ch1_axis in [field_processing]. '
                            f'The current value is "{ch1_axis}" and the mark suggests ch1_axis = "{axis}".')
    elif sensor == 3:
        findings.append("CH1 is at an oblique angle. Measure the probe angle or check its mechanical alignment.")
    else:
        findings.append("Identify the CH1 sensing axis before changing ch1_axis.")
    return findings


def check_stage(config: ProjectConfig) -> int:
    hw = config.hardware
    try:
        if not hw.stage_serial_port.strip():
            raise ValueError("Set EFIELD_STAGE_SERIAL_PORT in the .env file.")
        for point in (ZERO, BASE, INCLINATION, (-ANGLE, 0), (0, -ANGLE), ARC):
            config.angular_calibration.commands_for(*point)

        print(f"Mechanical check on {hw.stage_serial_port}. Only the Arduino will be connected.\n"
              f"Disable stimulation. Check clearance for the move to zero and through ±{ANGLE}° on both axes.\n"
              "Keep the same view from above. Identify the pole and a mark on the support.\n"
              "Ctrl+C cancels further commands. It cannot stop a move already sent.")
        _confirm("Open the serial port? The Arduino may restart.")
        with closing(SerialMotorController(
            port=hw.stage_serial_port, baudrate=hw.stage_serial_baud,
            timeout_s=hw.stage_serial_timeout_s, movement_settling_s=config.robot.settling_time_s,
        )) as controller:
            controller.ping()
            stage = CalibratedAngularPositioner(controller, config.angular_calibration)
            findings = _inspect(stage, config.field_processing.ch1_axis)
    except (KeyboardInterrupt, EOFError):
        print("\nCheck cancelled. No automatic return to center was requested.")
        return 130
    except (OSError, RuntimeError, ValueError) as error:
        print(f"Check stopped. {error} Verify the stage position before trying again.")
        return 1
    print("\nFindings based on your observations")
    for finding in findings:
        print(f"- {finding}")
    print("Visual inspection cannot determine channel polarities or the exact angular offset. "
          "No files were changed.")
    return 0
