"""Overlay circular waveforms: python processing/plot_circular_waveforms.py RUN_DIRECTORY.

Saves circular_waveforms.png with signed local E1, E2, and instantaneous |E|
versus buffer time, plus a color key on the 75-mm spherical shell.
Uses the recorded pre-pulse baseline fraction and sensor calibration.
Uses the stored waveform at every measured point; no hardware is connected.
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from colorsys import hls_to_rgb
from pathlib import Path, PureWindowsPath

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from efield_control.field_processing import (
    SENSOR_LENGTH_M, SHELL_RADIUS_MM, field_in_fixed_frame, field_waveform,
    load_calibration, load_field_samples, load_points, load_records, load_waveform,
    project_hemisphere,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Circular run directory or its summary.csv")
    parser.add_argument("--config", type=Path, help="Override [field_processing] calibration from TOML")
    args = parser.parse_args(argv)
    summary = args.run / "summary.csv" if args.run.is_dir() else args.run
    try:
        records = load_records(summary)
        calibration = load_calibration(summary, args.config)
        project_hemisphere(*np.asarray([(r[0], r[1]) for r in records]).T)
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        parser.error('Plotting requires matplotlib: python -m pip install -e ".[analysis]"')

    records.sort(key=lambda point: abs(point[1]), reverse=True)
    fig = plt.figure(figsize=(15, 10), layout="constrained")
    grid = fig.add_gridspec(3, 2, width_ratios=(3, 1))
    axes = [fig.add_subplot(grid[0, 0])]
    axes.extend(fig.add_subplot(grid[row, 0], sharex=axes[0]) for row in (1, 2))
    key = fig.add_subplot(grid[:, 1])
    try:
        # shortcut: all traces stay in memory; reduce display samples if large scans exhaust RAM.
        for base, inclination, waveform in records:
            try:
                data = field_waveform(load_waveform(waveform), calibration)
            except (OSError, ValueError, csv.Error) as error:
                parser.error(str(error))
            time_us, ch1, ch2 = data.T
            x, y = project_hemisphere(base, inclination)
            distance = float(np.hypot(x, y))
            hue = (math.atan2(y, x) / (2 * math.pi)) % 1
            color = hls_to_rgb(hue, 0.3 + 0.4 * distance, 0.85) if distance else "black"
            for axis, values in zip(axes, (ch1, ch2, np.hypot(ch1, ch2))):
                axis.plot(time_us, values, color=color, linewidth=0.7 if distance else 2,
                          label=f"({base:g}, {inclination:g}) deg")
            key.scatter(calibration.radius_mm * x, calibration.radius_mm * y, color=color, s=45)
        for axis, title in zip(axes, ("E1 local (CH1)", "E2 local (CH2)",
                                      "Instantaneous tangential |E|: sqrt(E1(t)^2 + E2(t)^2)")):
            axis.set(title=title, ylabel="V/m")
            axis.grid(alpha=0.2)
        axes[-1].set_xlabel("Time from buffer start (us)")
        key.add_patch(plt.Circle((0, 0), calibration.radius_mm, fill=False, edgecolor="0.5"))
        key.set(title="Position colors\nAll zero inclinations: center", xlabel="x (mm)",
                ylabel="y (mm)", xlim=(-1.05 * calibration.radius_mm, 1.05 * calibration.radius_mm),
                ylim=(-1.05 * calibration.radius_mm, 1.05 * calibration.radius_mm))
        key.set_aspect("equal", adjustable="box")
        key.grid(alpha=0.2)
        fig.suptitle(f"{summary.parent.name} | {len(records)} stored waveforms | darker = nearer center\n"
                     f"Baseline: first {100*calibration.baseline_fraction:g}% | CH1 axis: {calibration.ch1_axis}\n"
                     f"Lengths (m): {calibration.effective_lengths_m} | gains: {calibration.gains} | polarities: {calibration.polarities}")
        output = summary.parent / "circular_waveforms.png"
        fig.savefig(output, dpi=180)
    finally:
        plt.close(fig)
    print(f"Plot saved: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
