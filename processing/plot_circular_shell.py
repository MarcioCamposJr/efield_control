"""Project a circular run onto a disk: python processing/plot_circular_shell.py RUN_DIRECTORY.

Saves circular_shell.png beside summary.csv without connecting to hardware.
Orthographic view of a calibrated hemisphere: base is azimuth, inclination tilts
from the central axis. Both angles must be in [-90, 90]. Requires saved waveforms.
Signed E is sampled at one common buffer time and rotated before interpolation.
Uses recorded sensor calibration (historical defaults for older runs).
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from efield_control.field_processing import (
    is_projected_disk, load_calibration, load_field_samples, merge_positions, project_hemisphere,
)


def interpolate_shell(points, *, projected_disk=False):
    """Interpolate XYZ within the physical hull and angular limits, then enforce tangency."""
    import matplotlib.tri as tri

    data = np.asarray(points, dtype=float)
    coordinates = data[:, :2]
    positions, fields, inverse = merge_positions(data)
    if (len(positions) < 3 or np.linalg.matrix_rank(positions - positions[0]) < 2
            or np.linalg.matrix_rank(coordinates - coordinates[0]) < 2):
        return None
    triangulation = tri.Triangulation(*positions.T)
    x, y = np.meshgrid(
        np.linspace(positions[:, 0].min(), positions[:, 0].max(), 241),
        np.linspace(positions[:, 1].min(), positions[:, 1].max(), 241),
    )
    azimuth = np.rad2deg(np.arctan2(y, x))
    inclination = np.rad2deg(np.arcsin(np.minimum(np.hypot(x, y), 1)))
    # shortcut: angular bounds describe rectangular scans; use mesh connectivity for irregular acquisition paths.
    lower, upper = coordinates.min(axis=0) - 1e-9, coordinates.max(axis=0) + 1e-9
    covered = (np.hypot(x, y) < 1e-12) & (lower[1] <= 0 <= upper[1])
    # Negative inclination has the same XY position as positive inclination with base shifted by 180 degrees.
    for shift, sign in ((0, 1), (-180, -1), (180, -1)):
        covered |= ((lower[0] <= azimuth + shift) & (azimuth + shift <= upper[0])
                    & (lower[1] <= sign * inclination) & (sign * inclination <= upper[1]))
    field = np.ma.stack([
        tri.LinearTriInterpolator(triangulation, values)(x, y)
        for values in fields.T
    ], axis=-1)
    if not projected_disk:
        field.mask = np.ma.getmaskarray(field) | ~covered[..., None]
    normal = np.stack((x, y, np.sqrt(np.maximum(0, 1 - x*x - y*y))), axis=-1)
    field -= np.ma.sum(field * normal, axis=-1)[..., None] * normal
    magnitude = np.ma.sqrt(np.ma.sum(field * field, axis=-1))
    return x, y, (field[..., 0], field[..., 1], magnitude)


def sparse_vector_indices(x, y) -> list[int]:
    """Keep measured arrow origins at least 0.2 shell radii apart on screen."""
    selected = []
    for index in range(len(x)):
        if np.all(np.hypot(x[index] - x[selected], y[index] - y[selected]) >= 0.2):
            selected.append(index)
    return selected


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="Circular run directory or its summary.csv")
    parser.add_argument("--time-us", type=float,
                        help="Common buffer time; default: |E| peak at the strongest summary position")
    parser.add_argument("--config", type=Path, help="Override [field_processing] calibration from TOML")
    args = parser.parse_args(argv)
    summary = args.run / "summary.csv" if args.run.is_dir() else args.run
    try:
        calibration = load_calibration(summary, args.config)
        disk = is_projected_disk(summary)
        points, time_us = load_field_samples(summary, args.time_us, calibration)
        positions, fields, _ = merge_positions(points)
    except (OSError, ValueError, csv.Error) as error:
        parser.error(str(error))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        parser.error('Plotting requires matplotlib: python -m pip install -e ".[analysis]"')

    try:
        interpolated = interpolate_shell(points, projected_disk=disk)
    except (ValueError, RuntimeError) as error:
        parser.error(f"Cannot interpolate the measured angles: {error}")
    if interpolated is None:
        print("Interpolation skipped: angular and physical coverage must both span an area.")
    x, y = positions.T
    magnitude = np.linalg.norm(fields, axis=1)
    fig, axes = plt.subplots(1, 3, figsize=(15, 5), sharex=True, sharey=True,
                             layout="constrained")
    angles = np.linspace(-90, 90, 181)
    try:
        for panel, (axis, values, title) in enumerate(zip(
            axes, (fields[:, 0], fields[:, 1], magnitude),
            ("E_x (fixed frame)", "E_y (fixed frame)", "Tangential |E| (includes E_z)"),
        )):
            boundary = plt.Circle((0, 0), calibration.radius_mm, fill=False,
                                  edgecolor="0.4", linewidth=1, zorder=3)
            axis.add_patch(boundary)
            limit = float(np.max(np.abs(values)))
            if interpolated is not None:
                limit = max(limit, float(np.ma.max(np.abs(interpolated[2][panel]))))
            limit = limit or 1.0
            colors = dict(cmap="RdBu_r" if panel < 2 else "viridis",
                          vmin=-limit if panel < 2 else 0, vmax=limit)
            if interpolated is None:
                plot = axis.scatter(calibration.radius_mm * x, calibration.radius_mm * y,
                                    c=values, s=25, zorder=1, **colors)
            else:
                grid_x, grid_y, signals = interpolated
                plot = axis.pcolormesh(calibration.radius_mm * grid_x, calibration.radius_mm * grid_y,
                                       signals[panel], shading="gouraud", zorder=1,
                                       rasterized=True, **colors)
                plot.set_clip_path(boundary)
            for angle in range(-90, 91, 30):
                fixed = np.full_like(angles, angle)
                gx, gy = project_hemisphere(fixed, angles)
                axis.plot(calibration.radius_mm * gx, calibration.radius_mm * gy,
                          color="0.8", linewidth=0.6, zorder=2)
            for tilt in (30, 60):
                axis.add_patch(plt.Circle((0, 0), calibration.radius_mm * np.sin(np.deg2rad(tilt)),
                                          fill=False, edgecolor="0.8", linewidth=0.6, zorder=2))
            axis.set(title=title, xlabel="x (mm)",
                     xlim=(-1.05 * calibration.radius_mm, 1.05 * calibration.radius_mm),
                     ylim=(-1.05 * calibration.radius_mm, 1.05 * calibration.radius_mm))
            axis.set_aspect("equal", adjustable="box")
            for spine in axis.spines.values():
                spine.set_visible(False)
            fig.colorbar(plot, ax=axis, label="V/m")
        nonzero = np.flatnonzero(np.hypot(fields[:, 0], fields[:, 1]) > 1e-12 * magnitude.max())
        indices = nonzero[sparse_vector_indices(x[nonzero], y[nonzero])]
        if len(indices):
            arrows = axes[-1].quiver(calibration.radius_mm * x[indices], calibration.radius_mm * y[indices],
                                     fields[indices, 0], fields[indices, 1],
                                     angles="xy", scale_units="xy",
                                     scale=8 * magnitude.max() / calibration.radius_mm, pivot="mid",
                                     width=0.005, color="black", edgecolor="white",
                                     linewidth=0.3, zorder=4)
            arrows.set_clip_path(axes[-1].patches[0])
        axes[0].set_ylabel("y (mm)")
        method = "linear interpolation" if interpolated is not None else "measured points only"
        fig.suptitle(f"{summary.parent.name} | {len(points)} captures | {len(positions)} positions | {method}\n"
                     f"R={calibration.radius_mm:g} mm | t={time_us:g} us from buffer start | baseline: first {100*calibration.baseline_fraction:g}%\n"
                     f"CH1 axis: {calibration.ch1_axis} | lengths (m): {calibration.effective_lengths_m} | gains: {calibration.gains}",
                     fontsize=10)
        output = summary.parent / "circular_shell.png"
        fig.savefig(output, dpi=180)
    finally:
        plt.close(fig)
    print(f"Plot saved: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
