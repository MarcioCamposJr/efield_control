"""Plot a circular run: python processing/plot_circular.py data/circular_TIMESTAMP.

Reads summary.csv and saves circular_map.png beside it. No hardware is opened.
Only measured angular positions are plotted; missing points are not interpolated.
Channel voltages use the recorded effective lengths and analog gains.
The combined p-p index is not an instantaneous vector magnitude.
Requires matplotlib from the project's optional analysis dependencies.
"""

from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np


import sys

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from efield_control.field_processing import (
    COLUMNS, SENSOR_LENGTH_M, SHELL_RADIUS_MM, field_in_fixed_frame,
    is_projected_disk, load_calibration, load_points, project_hemisphere,
)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Run directory or its summary.csv file")
    parser.add_argument("--config", type=Path, help="Override [field_processing] calibration from TOML")
    args = parser.parse_args(argv)
    summary = args.run / "summary.csv" if args.run.is_dir() else args.run
    try:
        points = load_points(summary)
        calibration = load_calibration(summary, args.config)
        disk = is_projected_disk(summary)
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        parser.error('Plotting requires matplotlib: python -m pip install -e ".[analysis]"')

    base, inclination, ch1, ch2, magnitude = zip(*points)
    if disk:
        x, y = np.asarray(project_hemisphere(base, inclination)) * calibration.radius_mm
    else:
        x, y = base, inclination
    factors = 1 / (np.asarray(calibration.effective_lengths_m) * calibration.gains)
    ch1, ch2 = np.asarray(ch1) * factors[0], np.asarray(ch2) * factors[1]
    magnitude = np.hypot(ch1, ch2)
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), sharex=True, sharey=True,
                             layout="constrained")
    try:
        for axis, values, title in zip(axes, (ch1, ch2, magnitude),
                                       ("CH1 local peak-to-peak", "CH2 local peak-to-peak", "Combined p-p index")):
            plot = axis.scatter(x, y, c=np.asarray(values), marker="o" if disk else "s", s=18 if disk else 70,
                                cmap="viridis", vmin=0)
            axis.set(title=title, xlabel="x (mm)" if disk else "Base azimuth (deg)")
            if disk:
                axis.set_aspect("equal", adjustable="box")
            fig.colorbar(plot, ax=axis, label="V/m")
        axes[0].set_ylabel("y (mm)" if disk else "Inclination from axis (deg)")
        fig.suptitle(f"{summary.parent.name} | {len(points)} measured points\n"
                     f"Local p-p diagnostics only; combined index is not instantaneous |E|\n"
                     f"Lengths (m): {calibration.effective_lengths_m} | gains: {calibration.gains}")
        output = summary.parent / "circular_map.png"
        fig.savefig(output, dpi=180)
    finally:
        plt.close(fig)
    print(f"Plot saved: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
