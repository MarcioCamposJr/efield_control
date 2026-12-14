# E-field control

Modular system for centering a sensor relative to a coil and mapping the field
measured by a Red Pitaya.

## System workflows

1. **Centering**: the robot moves the sensor along `+X`, `-X`, `+Y`, and `-Y`.
   The Red Pitaya measures both channels while the algorithm maximizes
   `sqrt(Vpp(CH1)^2 + Vpp(CH2)^2)`. The step size is reduced when no meaningful
   improvement is found.
2. **Planar mapping**: the robot follows a serpentine X/Y path while preserving
   the Z coordinate and orientation of the origin pose.
3. **Circular mapping**: the angular stage follows a serpentine
   base/inclination path. The current serial protocol uses the `PING`, `CENTER`,
   `MOVEABS`, and `FIRE` commands.
4. **Coil alignment** sets the robot's absolute TCP angles at the current
   X/Y/Z without acquiring data or generating pulses.

The algorithms do not depend on a robot brand. `CartesianRobot` is the
contract implemented by both the Elfin and Dobot drivers. Likewise,
`AngularPositioner` allows the serial controller to be
replaced by Red Pitaya digital signals without changing the mapping logic.

## Project structure

- `efield_control/domain.py`: poses, waveforms, and measurements.
- `efield_control/ports.py`: robot, acquisition, pulse, and stage contracts.
- `efield_control/acquisition.py`: safe acquisition sequence.
- `efield_control/centering.py`: feedback-based sensor centering.
- `efield_control/mapping.py`: serpentine planar and circular maps.
- `efield_control/workflows.py`: high-level workflow composition.
- `efield_control/storage.py`: summary CSV and waveform persistence.
- `efield_control/configuration.py`: typed TOML and environment configuration.
- `efield_control/calibration.py`: angular and pose calibration transforms.
- `efield_control/field_processing.py`: shared signed waveform calibration and XYZ transforms.
- `efield_control/targeting.py`: offline export of single-coil runs to MATLAB calibration.
- `examples/`: equipment run and connection-check entry points only.
- `processing/`: offline plots, calibration export and MATLAB lookup-table generation.
- `efield_control/drivers/robots/elfin/`: self-contained Elfin implementation.
- `efield_control/drivers/robots/dobot/`: self-contained six-axis Dobot V3
  implementation, using the same robot contract as Elfin.
- `efield_control/drivers/red_pitaya/`: self-contained SCPI implementation and
  project-level Red Pitaya adapters.
- `efield_control/drivers/stimulators/mtms/`: isolated mTMS API integration.
- `efield_control/drivers/`: serial controller and simulation adapters.
- `firmware/arduino_hemispherical_stage/`: uploadable Arduino firmware for the
  two-servo hemispherical mapping stage.

## Validation without hardware

```powershell
uv sync --extra dev
uv run pytest
```

For offline plots and calibration export, install the analysis dependency
group with `uv sync --extra dev --extra analysis` and use the `processing/` commands.

The centering tests use a Gaussian field with a known center to validate the
search without moving real hardware. `examples/center_sensor.py` runs real
hardware centering.

## Configuration and calibration

Experiment parameters come from the selected TOML file, with built-in defaults
for omitted fields. Hardware identity and endpoints come from `.env`, with
existing process environment variables taking priority:

```text
Experiment parameters: TOML > built-in safety defaults
Hardware: process environment > .env > built-in defaults
```

Local device endpoints belong in `.env`, which is ignored by Git. Copy
`.env.example` when setting up another machine. Experiment parameters live in
`config/default.toml`, while hardware-specific calibration lives in:

- `config/calibration/angular_stage.toml`;
- `config/calibration/sensor_pose.toml`.

Each supplied configuration file documents every section and parameter inline,
including units, accepted choices, ignored fields, and hardware-safety notes.
Start by copying `.env.example`, then review `config/default.toml` and both
calibration files before the first hardware run.

Experiment TOML files intentionally do not accept a `[hardware]` section. IP
addresses, network ports, serial ports, baud rates, and serial timeouts must be
defined through `.env` or process environment variables. Protocol defaults
remain typed in Python, but there is only one user-editable source for device
endpoints.

Inspect the fully resolved configuration without connecting to hardware:

```powershell
uv run efield-control show-config
```

The angular stage uses logical angles centered at zero. Each motor command is
calculated as:

```text
command = center_command + direction * scale * logical_angle
```

Every command is checked against its calibrated minimum and maximum before a
hardware connection is opened. The initial angular calibration uses the legacy
physical centers of 90 degrees for the base and 92 degrees for inclination.

`coil_center_guess` is added to the robot's current pose before feedback
centering starts. `sensor_to_tcp` is recorded in run metadata but is not yet
applied as a rigid transform because the final mounting geometry is still
required.

Every experiment writes `resolved_config.json` beside `summary.csv`, recording
the loaded configuration, calibration, environment-resolved endpoints, and
effective settings used for that run.

## Operational commands

**Dobot users** should clear the workspace before any robot connection,
including the connection check. The program can power on and enable the arm
automatically. Confirm that mode 3 means power off on your firmware and
select TCP/IP control on the controller.

Check all four configured device connections without running an experiment:

```powershell
python examples/check_connections.py
```

The example reads the existing `.env`, experiment TOML, and calibration files.
The examples also support `python -m examples.<name>`. When launched by file
path (including the IDE Run button), they prefer this checkout over an installed
copy for that Python process only. The examples resolve configuration
files relative to the checkout, so they can be launched from another directory.
No installation, persistent environment change, or working-directory change is needed.
It reports `OK` or `FAIL` and a reason for each device, then lists those that
passed. One failure does not skip the other checks. All connections are closed.
The exit code is 0 when every device passes, 1 if a device check fails, or 2 if
configuration cannot be loaded.

The robot check connects and reads the TCP pose. As in other Dobot routines,
it automatically sends `PowerOn()` in mode 3 and `EnableRobot()` in mode 4
when the error, running and enabled flags are all zero. It waits for fresh
feedback after each command and skips both commands if already enabled and
idle. The check sends no movement commands and leaves the arm enabled after
disconnecting. If communication fails, verify the arm state at the controller
before trying again.

If Dobot feedback reports an invalid operating state, the check shows that
TCP/feedback connected, prints the state flags, and reads `GetErrorID()`
before closing. This remains `FAIL` because the
robot is not ready to operate; alarms are never cleared automatically.
The microcontroller check sends only `PING` and requires `PONG`;
opening USB serial may reset the board, so a timed-out first PING is retried once.
The Red Pitaya check reads `*IDN?` over SCPI. The mTMS check starts and closes
the API device/session without charging or firing. It requires an Operational
device and a Started session and applies best-effort deadlines to public API
calls using the `[mtms]` timeout settings in TOML. Native SDK waits may delay
these deadlines; all communication goes through MTMSApi's public methods.
The real API check runs on the ROS Linux host's main Python thread; see the
[mTMS integration notes](efield_control/drivers/stimulators/mtms/README.md).
These checks do not prove acquisition quality
or movement accuracy and send no motion, servo, acquisition-arm, or pulse commands.

**Guided angular stage check**

Disable stimulation and check clearance from the current position to the
calibrated center and through ±15° on both axes. Mark the physical pole and
a point on the moving support. Keep the same viewing direction from above.

```powershell
python -m efield_control.cli check-stage --confirm-hardware MOVE_ONLY
```

Type `YES` when prompted before opening the Arduino serial port and before
each move, including returns to zero. Enter the number that matches what you
observe. The check compares the two axes at the pole, tests the opposite
radial displacement and checks for an arc away from the pole. Only the Arduino
is used. No pulse commands are sent. The final assessment leaves the calibration
unchanged. Visual inspection cannot establish electrical polarity or exact roll.

Use `Q` at a prompt or Ctrl+C to cancel. Cancellation prevents further commands
and leaves the stage without an automatic return. It cannot stop a move already sent.

To align a coil mounted in line with the robot tool, edit the absolute TCP
angles in `config/default.toml`. Each omitted angle defaults to zero degrees.

```toml
[coil_alignment]
rx_deg = 0.0
ry_deg = 0.0
rz_deg = 0.0
```

Verify that the stationary robot reports its pose in the same tool and reference
frames used for motion. The newer Elfin API sends `TCP_5coil` and `Base`.
Check clearance for the entire rotation, including the coil and cables.
The target preserves the current TCP X/Y/Z. The coil center can move if it
is offset from the TCP.

```powershell
python -m efield_control.cli align-coil --confirm-hardware MOVE_ONLY
```

This standalone command prints the initial, target and final poses in
`[X, Y, Z, RX, RY, RZ]` order (mm, degrees). It uses the configured Elfin or
Dobot and the motion settings in `[robot]`. It applies no `coil_center_guess`
offset. Centering and mapping never run alignment automatically.

Commands that can generate pulses require `--confirm-hardware MOVE_AND_FIRE`.
Review every parameter before using them.

The CLI selects the operation and file paths only. Acquisition settings, pulse
source, repetitions, robot speed, map ranges, and output settings are edited in
TOML, not passed as command-line overrides. For example, edit `[pulse].source`
to choose `mtms_api`, and `[planar_mapping]` to change the planar grid.

```powershell
uv run efield-control center --help
uv run efield-control planar --help
uv run efield-control circular --help
```

Run an experiment using the parameters already saved in the files:

```powershell
python -m efield_control.cli center --confirm-hardware MOVE_AND_FIRE
python -m efield_control.cli planar --confirm-hardware MOVE_AND_FIRE
python -m efield_control.cli circular --confirm-hardware MOVE_AND_FIRE
```

Run sensor centering directly from the example:

```powershell
python examples/center_sensor.py --confirm-hardware MOVE_AND_FIRE
```

This uses the configured Elfin or Dobot, Red Pitaya CH1/CH2, and `[pulse].source`.
It starts at the current TCP pose plus `coil_center_guess`, searches X/Y for the
largest `sqrt(Vpp(CH1)^2 + Vpp(CH2)^2)`, reduces the step when no meaningful
improvement is found, and finishes at the best measured position. Z and
orientation remain fixed at the calibrated starting pose during the search.
Search limits come from `[centering]`; measurements and resolved settings are
saved under `[storage].output_directory`, relative to the working directory.
Centering, planar, and circular runs also print each completed measurement in the
terminal, with its position or angles, CH1/CH2 peak-to-peak values in volts,
combined magnitude, and repetition count. With multiple repetitions, the values
are the medians used by the algorithm, printed after all repetitions at the point
have completed; this is not a continuous oscilloscope stream.
Planar and circular maps prefix each measurement with the number of saved
points, grid size, completion percentage and estimated time remaining, e.g.
`[Step 3/12 (25.00%)] [Remaining ~0:01:30]`. The estimate uses the average
elapsed time per saved point, including any pauses.
For the IDE Run button, add `--confirm-hardware MOVE_AND_FIRE` to the script
arguments. Without it the operation is blocked before connecting to hardware.

During centering, planar, or circular acquisition, focus the terminal running
the command and press a key, without Enter (upper or lower case):

- **P**: pause after saving the current point.
- **R**: resume the paused process.
- **S**: stop after saving the current point, including while paused.
- **Ctrl+C**: request interruption without waiting for a point checkpoint.

Keys are checked before the scan and after each saved point, including all its
repetitions. A key pressed during motion, pulse generation, acquisition, or device
startup takes effect at the next checkpoint. During pause the connections remain
open and no next point is started. S takes priority over other queued commands
and uses the normal interruption cleanup (exit code 130), preserving saved CSVs
and waveforms. Driver/native calls and cleanup can delay Ctrl+C completion, and
the current incomplete point may not be saved. Single-key control requires a real
interactive terminal on Linux/macOS or Windows; an IDE output panel or redirected
input may not support it. Terminal settings are restored when the run exits.
Pausing does not explicitly discharge the stimulator; its configured behavior
still applies. These controls are not an emergency stop. Resuming after ending
the process or restoring an interrupted run from disk is not supported.

Test only the stimulator, without robot movement or sensor acquisition:

```powershell
python examples/pulse_stimulator.py --confirm-hardware MOVE_AND_FIRE
```

The example sends `[pulse_test].count` pulse commands (default 3), waiting
`[pulse_test].interval_s` seconds (default 2) after completion before the next
command. Edit these in `config/default.toml`. It uses `[pulse].source`:
`serial` sends Arduino FIRE commands, `redpitaya` toggles the configured digital
pin without arming acquisition, and `mtms_api` charges and pulses the channel
at `[mtms].target_voltage_v`, then closes/discharges through the mTMS driver.
For multiple API pulses, the interval must meet
`[mtms].minimum_inter_pulse_interval_s`. The electrical trigger sources do not
configure stimulator charge or intensity; prepare the stimulator separately.
Progress reports completed commands; physical pulses are not verified by
acquisition. Errors or Ctrl+C stop the sequence and attempt connection cleanup.
The same operation is available as `python -m efield_control.cli pulse-test
--confirm-hardware MOVE_AND_FIRE`.

Acquire a planar map without running sensor centering:

```powershell
python examples/acquire_planar.py --confirm-hardware MOVE_AND_FIRE
```

Position the sensor before starting. The current robot TCP pose is the map
origin; `[planar_mapping]` defines X/Y offsets and steps. Acquisition follows a
serpentine path with fixed Z and orientation, using the configured pulse source
and saving the summary, waveforms, and resolved configuration. The example does
not apply `coil_center_guess` or search for a signal maximum.

Acquire a circular map without running sensor centering:

```powershell
python examples/acquire_circular.py --confirm-hardware MOVE_AND_FIRE
```

Position the sensor before starting. By default, `[circular_mapping]` defines
the logical base and inclination angles and steps. The serial angular stage
traverses the grid in a serpentine path, using `angular_stage.toml` to convert angles to
physical servo commands and validate the entire path before connecting.
`center_before_mapping` optionally positions the stage at calibrated angular
zero before the grid; this is a fixed positioning move without signal-based
sensor centering. The robot is not connected. Acquisition uses Red Pitaya and
the configured pulse source, saving the summary, waveforms, and resolved settings.

**Circular acquisition with spacing in the XY projection**

To sample a disk on the hemisphere, uncomment these lines in the existing
`[circular_mapping]` section of `config/default.toml`. Use the same circular
acquisition command. Comment them out again to restore the angular sweep.

```toml
projected_radius_mm = 41.1
spacing_mm = 2.48
radial_axis = "inclination"
```

The example selects 1,003 points on a triangular grid, including the center
once. The radius is a cutoff in the top view. The outermost point can fall
slightly inside that cutoff. Spacing is the distance between nearest neighbors
in XY. Travel between columns and distances along the curved surface can be
larger. The physical radius in `[field_processing].radius_mm` determines the
height and tilt of each point. Keep it set to the measured probe trajectory.

The disk replaces the angular start, stop and step settings. Check the full
range of motion, including −90° azimuth along the Y axis. The calibrated motor
limits still apply. Use `check-stage` to identify which motor moves the tip away
from the pole. Set `radial_axis = "base"` only if that test confirms it.
This setting assigns the motors independently of the sensor's `ch1_axis`.

The summary records planned XYZ in millimeters relative to the sphere center.
The logical columns `base_deg` and `inclination_deg` always mean azimuth and
signed tilt. When the radial motor is `base`, the stage receives those angles
in reverse order before servo calibration. The run saves that choice in
`resolved_config.json`. These coordinates are commanded targets without encoder feedback.

Plot a completed or interrupted circular run using its results directory:

```bash
python processing/plot_circular.py data/circular_YYYYMMDD_HHMMSS
```

This writes `circular_map.png` beside `summary.csv`, with three panels showing
local CH1 peak-to-peak, local CH2 peak-to-peak, and the combined p-p index at each
measured position. Projected disks use XY axes in millimeters. Angular sweeps
use base and inclination in degrees. Each channel uses its recorded effective
length and analog gain to display V/m. The combined index is the hypotenuse of
these two calibrated p-p amplitudes; it combines channel extrema and is not an
instantaneous vector magnitude. Channels are in the moving
sensor frame. Each panel has its own color scale; missing points are not
interpolated. The script also accepts the `summary.csv` path directly.
It opens no hardware and requires Matplotlib from the optional analysis group
(`python -m pip install -e ".[analysis]"`, or `uv sync --extra analysis`).
This amplitude diagnostic does not reconstruct field directions.

View the spherical shell as a circular disk with orthographic projection:

```bash
python processing/plot_circular_shell.py data/circular_YYYYMMDD_HHMMSS
```

This saves `circular_shell.png` with fixed-frame `E_x`, `E_y`, and tangential
`|E|` in V/m, plus sparse projected vectors in the magnitude panel. The magnitude
includes the reconstructed `E_z`, even though arrows show only X/Y. Axes use mm
on the recorded physical-radius shell, with a 30-degree angular grid (75 mm by default).

Base is azimuth about Z; inclination tilts from +Z toward +X when base is zero.
Both logical angles must be within `[-90, 90]` degrees. Coordinates are
`x/R = sin(inclination) * cos(base)` and `y/R = sin(inclination) * sin(base)`.
Every zero-inclination measurement is at the center, regardless of base angle.
The default channel convention is CH1 along increasing inclination and CH2
along the transported perpendicular tangent. Configure `ch1_axis` and each
channel polarity in `[field_processing]` to match the actual wiring.
At positive inclination, CH2 points along increasing azimuth. Local signed components
are rotated with `R_z(base) R_y(inclination) [E1, E2, 0]` before interpolation.
This convention must be checked against the actual channel wiring: swapping
channels without correcting polarity can reflect directions, not just rotate them.

Saved waveforms are required (`storage.save_waveforms=true`). The configured
initial buffer fraction must precede the pulse; its median is subtracted as a
baseline. Each signed channel uses its own effective length, gain and polarity. The default common time is the instantaneous `|E|` peak of
the stored waveform at the position with the largest summary p-p index. All
positions are sampled at that same buffer time, using linear time interpolation;
times outside a waveform are rejected. Captures must share trigger timing and
buffer placement. A chosen pulse phase can be selected explicitly:

```bash
python processing/plot_circular_shell.py data/circular_YYYYMMDD_HHMMSS --time-us 530
```

The time is in microseconds from the buffer start, not from the trigger.
Coincident physical positions are averaged in the fixed frame. Linear interpolation
of XYZ components stays inside the measured XY convex hull. Angular sweeps also
respect the acquired base and inclination limits. The plot projects interpolated
vectors back onto the spherical tangent plane before computing `|E|`.
Missing regions outside that hull stay empty. If angular or physical
coverage does not span an area, only measured positions are plotted. Arrow
origins stay at least `0.2 R` (15 mm) apart on screen. The script accepts
`summary.csv` directly and uses the same optional Matplotlib dependency,
without opening hardware. Use `plot_circular.py` for summary-only runs.

Overlay the stored time series from all circular coordinates in three panels:

```bash
python processing/plot_circular_waveforms.py data/circular_YYYYMMDD_HHMMSS
```

This saves `circular_waveforms.png` with signed local `E1`, `E2`, and instantaneous
`sqrt(E1(t)^2 + E2(t)^2)` in V/m. It uses the same recorded baseline, sensor
lengths, gains and wiring polarities as the shell plot. Every physical
position has the same color across panels, with a projected physical-radius shell color
key on the right. All zero-inclination captures are black and thicker, including
different base orientations. Other colors get lighter toward the rim, with hue
indicating projected direction. Missing coordinates are not invented. Time is
in microseconds from the saved buffer start, without trigger alignment or
filtering. Requires saved waveforms (`[storage].save_waveforms=true`);
with repeated acquisitions, only the last waveform at each point was stored,
whereas the summary contains median metrics. Copied run folders are supported.

## Offline calibration and targeting tables

All processing lives in `processing/`; `examples/` contains only equipment run
and connection-check entry points. The processing commands never connect to hardware.
Install the existing analysis extra with `uv sync --extra dev --extra analysis`.

`[field_processing]` in `config/default.toml` records the probe-tip radius,
effective length and analog gain of each channel, wiring polarities, CH1 tangent
axis, and pre-pulse baseline fraction. New acquisitions include these values in
`resolved_config.json`. Plots use that saved calibration; pass `--config PATH`
to explicitly override it. Older plots without calibration metadata use the
historical defaults, which must be checked before interpreting their V/m values.

Acquire one map per mTMS channel with the same physical origin, mounting, grid,
trigger timing and pulse waveform. Keep `save_waveforms=true`. For the current
backend, provide channels **0 through 4**. The exporter also supports other channel
counts for calibration, but the backend table generator deliberately requires five.

Export the signed vectors at a **chosen common time from buffer start**:

```powershell
python processing/export_targeting_calibration.py data/coil0 data/coil1 data/coil2 data/coil3 data/coil4 --time-us 530 --output calibration.mat
```

530 us is only an example: select a pulse phase after the baseline from your
waveform plot and confirm trigger alignment. The exporter never selects a separate
peak for each coil. Older acquisitions without saved `[field_processing]` require
`--config config/default.toml` (or another explicit processing TOML).

The export checks matching physical positions, acquisition timing and calibration,
sorts the hardware channel indices, merges coincident positions after XYZ rotation,
and normalizes different reference voltages and reversed acquisition pulses to the
positive default pulse polarity. It uses the **last stored waveform** at each point;
summary medians do not reconstruct discarded repetitions. Voltage proportionality,
physical channel orientation and pulse alignment still need experimental validation.
No extrapolation or plot interpolation enters the exported calibration.

`calibration.mat` contains `pos` (N x 3, metres), `fieldData` (N x 3 x coils, V/m),
`load_voltage` (volts), `radius_m`, `channels` and `provenance_json`. Existing outputs
are never overwritten. The voltage is the API's recorded requested capacitor voltage,
not an independent voltage measurement.

Use MATLAB and the original targeting repository to compute a small preview first:

```matlab
addpath('C:/Repositorios/efield_control/processing');
targeting = 'G:/Meu Drive/targeting'; % use the actual checkout on the MATLAB host
positions = -1:1;
angles = [0,90];
generate_targeting_table('calibration.mat', targeting, 'preview_genetic.csv', positions, angles, 'GA');
generate_targeting_table('calibration.mat', targeting, 'preview_least-squares.csv', positions, angles, 'LSQ');
```

GA requires the MATLAB Global Optimization Toolbox and the existing optimizer.
LSQ requires the targeting repository's tmslib/lmk dependencies. The generator
reuses these algorithms; it does not replace them with a different Python solver.
The LSQ reference model uses the physical radius; geometry passed to the old 70-mm
helpers is normalized consistently while measured field values remain unchanged.
Errors are reported back in physical millimetres. No edits to the targeting checkout
are required.

Each target is checked against measured coverage, finite outputs, a field maximum
within 5 mm, and default error limits of **0.5 mm and 5 degrees**. An optional final
argument `[location_mm, direction_deg]` changes those two error limits explicitly.
The generator always writes `<output>.errors.csv`; if any target fails, it does
**not** publish a backend CSV. A missing dependency fails before optimization.

After validating preview predictions on the bench, the current backend grid is
`positions=-18:18` and `angles=0:359`: **492840 rows per algorithm**. Generate the
two files using the actual `COIL_ARRAY` name:

```matlab
generate_targeting_table('calibration.mat', targeting, 'MY_COIL_ARRAY_genetic.csv', -18:18, 0:359, 'GA');
generate_targeting_table('calibration.mat', targeting, 'MY_COIL_ARRAY_least-squares.csv', -18:18, 0:359, 'LSQ');
```

These CSVs have **no header**, with `x,y,angle,V1,V2,V3,V4,V5`; voltages are signed
capacitor volts **per 1 V/m**. A small preview must never replace a full backend
lookup table. This code neither copies tables to the backend nor deploys them.
The current backend expects both algorithms' files under `src/targeting/data/`;
rebuild its targeting image after replacing validated files.

Run the Python suite with `uv run pytest`. The MATLAB contract/geometry self-check
uses a stub optimizer and does not validate numerical convergence of GA or LSQ:

```matlab
addpath('C:/Repositorios/efield_control/tests');
test_targeting_pipeline(targeting);
```

Alternative files can be selected before the subcommand:

```powershell
uv run efield-control `
  --config config/default.toml `
  --env-file .env `
  --angular-calibration config/calibration/angular_stage.toml `
  --sensor-calibration config/calibration/sensor_pose.toml `
  show-config
```

Planar map limits are offsets relative to the robot's current pose. Circular
map values are logical angles converted to calibrated servo commands. Every run creates
a new directory containing `summary.csv` and one waveform per point.

## Hardware composition

Hardware adapters never connect merely because the package was imported. The
application explicitly creates:

- `ElfinRobotAdapter` or `DobotRobotAdapter`, selected by `EFIELD_ROBOT_TYPE`;
- `RedPitayaAcquisition`;
- a pulse source such as `RedPitayaDigitalPulse` or `SerialMotorController`;
- `CenterSensorWorkflow`, `PlanarMapping`, or `CircularMapping`.

When the Red Pitaya generates the pulse, share its SCPI client with the digital
output adapter: `RedPitayaDigitalPulse(acquisition.client)`. For the current
circular setup, one `SerialMotorController` instance can serve as both the
angular positioner and pulse source.

The pulse source also accepts `mtms_api`. Its single-channel client charges the
selected channel, schedules stimulation and trigger out for the same device
timestamp, waits for completion, and optionally discharges the channel. This
keeps electrical and API-based stimulation interchangeable without coupling
acquisition or mapping code to the vendor library.

The mTMS API and its dependencies must already be importable in the Python
environment used to run the project. Run project commands directly:

```bash
python -m efield_control.cli show-config
```

The integration imports `MTMSApi` and `ExecutionCondition` from the existing
environment. It does not install packages, run setup scripts, or modify the
Python import path or environment variables. If imports fail, the operation
stops with an error. See `efield_control/drivers/stimulators/mtms/README.md`
for integration details.

The low-level SCPI client remains available for direct use through:

```python
from efield_control.drivers.red_pitaya import scpi
```

For Dobot CR/Nova V3, set `EFIELD_ROBOT_TYPE=dobot` in `.env`.
Both manufacturers use `EFIELD_ROBOT_HOST`. Dobot keeps the existing controller
frames. Alignment, centering, planar mapping and robot checks automatically
power on and enable the arm as needed at connection time. They never clear
alarms or try to re-enable a disabled arm during a run. See
[Dobot driver details](efield_control/drivers/robots/dobot/README.md) for protocol
scope and movement checks. Elfin remains the default. Robot selection is not
accepted in TOML or CLI arguments. `EFIELD_ELFIN_USE_NEW_API` also belongs in
`.env` and selects the Elfin protocol variant.

The `[robot]` TOML section contains shared speed, movement and socket timeouts,
settling time, and target tolerances. Both drivers apply these parameters before
allowing a measurement; Elfin uses its speed ratio and Dobot sets the global
SpeedFactor before each MovL. Dobot's global rate is not restored on disconnect.

To command the circular stage through the Red Pitaya, define the DIO pins and
the electrical motion-complete handshake.
