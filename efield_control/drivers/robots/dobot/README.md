# Dobot driver

Self-contained driver for six-axis Dobot CR/Nova controllers using the V3 TCP/IP
protocol represented by the reference project. It does not support V4/CRA/E6 or
four-axis MG400/M1 controllers. No external SDK or new dependency is required.

The implementation follows [Dobot's V3 protocol and SDK](https://github.com/Dobot-Arm/TCP-IP-Python-V3),
including its 1440-byte feedback layout. The reference repository is not imported.

## Layers

- `connection.py`: ports 29999 (dashboard), 30003 (motion), and 30004 (feedback);
  complete replies, controller error codes, socket timeouts, and frame validation.
- `client.py`: background feedback reader, recent-state checks, and cleanup.
- `adapter.py`: the same `CartesianRobot` methods as Elfin: `connect`,
  `disconnect`, `current_pose`, `move_to`, and `stop`.
- `__init__.py`: public exports.

## Automatic startup

Clear the workspace and confirm that mode 3 means power off on your firmware
before connecting. The controller must be on and in TCP/IP mode. Constructing
the adapter opens no sockets. After starting the feedback reader, the client
waits two seconds and requires recent feedback. The adapter then calls
`ensure_ready()` automatically. Before activation, it queries `RobotMode()`
on port 29999 and checks it against a fresh feedback frame. If the dashboard
disconnects during this read, the driver replaces only that socket and repeats
the query once. A second failure or conflicting modes aborts startup before
any speed or movement command. Activation and movement commands are never retried.

| Feedback | Action |
| --- | --- |
| Mode 3, disabled, stopped, no fault | Send `PowerOn()` once and wait for mode 4 or an enabled, idle mode 5. |
| Mode 4, disabled, stopped, no fault | Send `EnableRobot()` once and wait for an enabled, idle mode 5. |
| Mode 5, enabled, stopped, no fault | Continue without activation commands. |
| Other initial states | Abort startup and close the connection. |

Each command requires a successful reply and fresh feedback within
`movement_timeout_s`. After `EnableRobot()`, the confirming frame must arrive
at least one second after the reply, matching the delay in `tms-robot-control`.
Startup sends no movement, alarm reset or control-mode
commands. The arm stays enabled after disconnect. Pose reads and movements
check controller state without attempting to restore power or enable the arm.

`connect(require_ready=False)` opens the diagnostic channels without activation.
The connection example then calls the same `ensure_ready()` so it can query
`GetErrorID()` before closing if the controller reports an invalid state.

## Selection

Select the robot and host only in `.env` (or existing process environment):

```dotenv
EFIELD_ROBOT_TYPE=dobot
EFIELD_ROBOT_HOST=192.168.5.1
```

The `[robot]` parameters in `config/default.toml` are shared with Elfin:
`speed_percent`, `socket_timeout_s`, `movement_timeout_s`, `settling_time_s`,
`position_tolerance_mm`, and `orientation_tolerance_deg`. Edit the TOML to change
motion parameters; command-line parameter overrides are not accepted.
Robot identity has no TOML or CLI override.
`EFIELD_ELFIN_USE_NEW_API` applies only to Elfin. Dobot's streaming feedback
freshness limit remains internal to the driver (one second by default).

```powershell
python -m efield_control.cli center --confirm-hardware MOVE_AND_FIRE
python -m efield_control.cli planar --confirm-hardware MOVE_AND_FIRE
```

Poses use the active tool/user frame with XYZ in mm and RX/RY/RZ in degrees.
The driver leaves those frames unchanged. Verify that the sensor pose and
map origin refer to the intended frame.

## Motion and failure behavior

As in `tms-robot-control`, the driver sends `SpeedFactor(N)` and then
`MovL(x,y,z,rx,ry,rz)` on the same movement connection (30003). The
[CR protocol](https://docs.trossenrobotics.com/dobot_cr_cobots_docs/tcpip_protocol/functions.html#speedfactor)
lists 29999 for `SpeedFactor`, so verify compatibility with the controller.
An error, missing reply or mismatched echo blocks movement without retry.
The speed factor changes the controller's global rate and persists on disconnect.

The [Dobot TCP FAQ](https://github.com/Dobot-Arm/TCP-IP-ROS-6AXis#faq)
documents a single client on port 29999. If feedback works but the dashboard
closes, check for another controller client and confirm TCP/IP control mode.
Feedback on port 30004 alone cannot establish that the dashboard is available.
Before sending `MovL`, the driver checks for a closed dashboard socket because
`ResetRobot()` uses that connection. This passive check cannot guarantee that
the controller will accept a stop command.

A zero error code confirms acceptance, not completion. `move_to()` requires new
feedback showing an idle controller at the target, within both tolerances, then waits for settling and
rechecks the pose before returning. A target already reached is a no-op.

Faults, dropped connections, stale feedback, rejected commands, invalid frames,
and motion timeouts propagate as errors. On movement failure or interruption,
the adapter attempts `ResetRobot()` on the dashboard channel, the V3 motion stop
command. This is a software stop, not a physical emergency stop. `disconnect()`
shuts down all sockets and joins the feedback reader.

Tests use simulated sockets and feedback. Controller compatibility, coordinate
frames, motion accuracy, and stop behavior still require hardware validation.

## Check an idle movement connection

Verify clearance for automatic startup and a 1 mm displacement in positive X
and back. Run these tests separately from the repository root.

```bash
python examples/check_dobot_idle.py --dx-mm 1 --wait-s 0 --confirm-hardware MOVE_ONLY
python examples/check_dobot_idle.py --dx-mm 1 --wait-s 20 --confirm-hardware MOVE_ONLY
```

Each invocation opens fresh connections, reads the current pose, waits, moves
by the requested X offset, and returns after confirmed arrival. It prints the
Python interpreter, poses, elapsed time, and failing stage. Adjust the offset
direction for your workspace; it must exceed the configured position tolerance.
Only the Dobot is connected: no acquisition, stimulator, or serial stage.
The driver commands and timeouts are unchanged. A failure aborts the test without
retrying or commanding a return because execution of the failed move is uncertain.
If only the delayed test fails, idle connection closure is a hypothesis to
investigate, not a proven cause. Preserve both outputs for comparison.

