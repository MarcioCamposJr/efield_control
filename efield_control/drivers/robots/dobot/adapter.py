"""Adapt six-axis Dobot V3 motion to the same CartesianRobot contract as Elfin."""

from __future__ import annotations

import math
import time

from efield_control.domain import Pose
from ..common import RobotMotionSettings, pose_matches
from .client import Dobot
from .connection import DobotFeedback, RobotStatus


class DobotStateError(RuntimeError):
    """Communication succeeded, but controller state does not allow operation."""


class DobotRobotAdapter:
    """Power on and enable on connection, then enforce readiness for each move."""

    def __init__(
        self,
        host: str,
        *,
        movement_timeout_s: float = 30.0,
        settling_time_s: float = 1.0,
        speed_percent: int = 10,
        socket_timeout_s: float = 3.0,
        feedback_max_age_s: float = 1.0,
        position_tolerance_mm: float = 0.1,
        orientation_tolerance_deg: float = 0.1,
        client: Dobot | None = None,
    ) -> None:
        RobotMotionSettings(
            movement_timeout_s=movement_timeout_s, settling_time_s=settling_time_s,
            speed_percent=speed_percent, socket_timeout_s=socket_timeout_s,
            position_tolerance_mm=position_tolerance_mm,
            orientation_tolerance_deg=orientation_tolerance_deg,
        )
        self._robot = client if client is not None else Dobot(
            host, socket_timeout_s=socket_timeout_s, feedback_max_age_s=feedback_max_age_s
        )
        self.movement_timeout_s = movement_timeout_s
        self.settling_time_s = settling_time_s
        self.speed_percent = speed_percent
        self.position_tolerance_mm = position_tolerance_mm
        self.orientation_tolerance_deg = orientation_tolerance_deg

    @staticmethod
    def _check_state(feedback: DobotFeedback, *, allow_running: bool = False) -> None:
        state = (f"robot_mode={feedback.robot_mode}, error_status={int(feedback.error)}, "
                 f"enabled={int(feedback.enabled)}, running={int(feedback.running)}")
        if feedback.error or feedback.robot_mode == RobotStatus.ERROR:
            raise DobotStateError(f"The Dobot controller reports an error ({state}).")
        allowed = {RobotStatus.IDLE, RobotStatus.RUNNING} if allow_running else {RobotStatus.IDLE}
        if not feedback.enabled or feedback.robot_mode not in allowed:
            raise DobotStateError(f"Dobot must be enabled and ready in TCP/IP mode ({state}).")
        if not allow_running and feedback.running:
            raise DobotStateError(f"Dobot is already executing a movement ({state}).")

    def connect(self, *, require_ready: bool = True) -> None:
        """Connect and prepare the arm unless opening a diagnostic connection.

        require_ready=False skips automatic power-on and enabling. Pose access
        and movement still enforce their controller state checks.
        """
        try:
            self._robot.connect()
            if require_ready:
                self.ensure_ready()
        except BaseException:
            self._robot.disconnect()
            raise

    def disconnect(self) -> None:
        self._robot.disconnect()

    def get_error_id(self) -> str:
        """Read active alarms over the dashboard connection without changing state."""
        return self._robot.connection.get_error_id()

    def ensure_ready(self) -> tuple[bool, bool]:
        """Return whether PowerOn and EnableRobot were sent, in that order."""
        mode = self._robot.connection.get_robot_mode()
        feedback = self._robot.feedback(after=time.monotonic())
        if mode != feedback.robot_mode:
            raise DobotStateError(
                f"Dobot dashboard reports mode {mode}, feedback reports mode {feedback.robot_mode}."
            )
        powered, feedback = self._power_on(feedback)
        return powered, self._enable(feedback)

    def power_on(self) -> bool:
        """Request power once from mode 3 and wait for disabled or ready feedback."""
        powered, _ = self._power_on(self._robot.feedback())
        return powered

    def _power_on(self, feedback: DobotFeedback) -> tuple[bool, DobotFeedback]:
        sent = False
        deadline = time.monotonic() + self.movement_timeout_s
        while not (feedback.error or feedback.running or feedback.enabled):
            if feedback.robot_mode == RobotStatus.DISABLED:
                return sent, feedback
            if not sent and feedback.robot_mode == RobotStatus.POWER_OFF:
                self._robot.connection.power_on()
                sent = True
            elif not sent or feedback.robot_mode not in {RobotStatus.POWER_OFF, RobotStatus.INITIALIZING}:
                break
            after = time.monotonic()
            remaining = deadline - after
            if remaining <= 0:
                raise TimeoutError("Timed out waiting for Dobot power-on confirmation.")
            feedback = self._robot.feedback(after=after, timeout_s=remaining)
        self._check_state(feedback)
        return sent, feedback

    def enable(self) -> bool:
        """Enable an idle, fault-free controller and wait for fresh ready feedback.

        Returns True if EnableRobot was sent, False if already enabled. This
        does not power on the arm, clear alarms, change control mode, or move.
        """
        return self._enable(self._robot.feedback())

    def _enable(self, feedback: DobotFeedback) -> bool:
        if (feedback.robot_mode != RobotStatus.DISABLED or feedback.error
                or feedback.running or feedback.enabled):
            self._check_state(feedback)
            return False

        deadline = time.monotonic() + self.movement_timeout_s
        self._robot.connection.enable_robot()
        # Require a fresh frame after the reference driver's one-second enable delay.
        after = time.monotonic() + 1.0
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("Timed out waiting for Dobot enable confirmation.")
            feedback = self._robot.feedback(after=after, timeout_s=remaining)
            if feedback.error or feedback.robot_mode == RobotStatus.ERROR:
                self._check_state(feedback)
            if feedback.robot_mode == RobotStatus.IDLE and feedback.enabled and not feedback.running:
                return True
            if feedback.robot_mode not in {RobotStatus.DISABLED, RobotStatus.IDLE} or feedback.running:
                self._check_state(feedback)
            after = time.monotonic()

    def current_pose(self) -> Pose:
        """Read the latest TCP pose in mm and degrees, in the controller's active frame."""
        feedback = self._robot.feedback()
        self._check_state(feedback, allow_running=True)
        return Pose(*feedback.pose)

    def _at_target(self, actual: tuple[float, ...], target: list[float]) -> bool:
        return pose_matches(
            actual, target, self.position_tolerance_mm, self.orientation_tolerance_deg
        )

    def move_to(self, pose: Pose) -> None:
        """Wait for an idle controller at the target before allowing sensor acquisition."""
        target = pose.as_list()
        if not all(math.isfinite(value) for value in target):
            raise ValueError("Dobot target coordinates must be finite.")
        feedback = self._robot.feedback()
        self._check_state(feedback)
        if self._at_target(feedback.pose, target):
            return
        try:
            deadline = time.monotonic() + self.movement_timeout_s
            self._robot.connection.move_linear(target, self.speed_percent)
            # A successful reply means accepted, not completed: require new feedback.
            after = time.monotonic()
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("Timed out waiting for Dobot motion completion.")
                feedback = self._robot.feedback(after=after, timeout_s=remaining)
                self._check_state(feedback, allow_running=True)
                if (
                    feedback.robot_mode == RobotStatus.IDLE
                    and not feedback.running
                    and self._at_target(feedback.pose, target)
                ):
                    break
                after = time.monotonic()
            time.sleep(self.settling_time_s)
            # Recheck after settling so a lost connection/alarm cannot silently allow firing.
            feedback = self._robot.feedback(after=after)
            self._check_state(feedback)
            if not self._at_target(feedback.pose, target):
                raise RuntimeError("Dobot moved away from the requested target while settling.")
        except BaseException:
            try:
                self.stop()
            except Exception:
                pass
            raise

    def stop(self) -> None:
        """Send the V3 ResetRobot stop command through the dashboard channel."""
        self._robot.connection.stop_robot()
