"""Read saved circular acquisitions and reconstruct signed tangential fields offline."""

from __future__ import annotations

import csv
import json
import math
from itertools import chain
from dataclasses import dataclass
from pathlib import Path, PureWindowsPath

import numpy as np

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    import tomli as tomllib


SENSOR_LENGTH_M = 0.00574
SHELL_RADIUS_MM = 75.0
COLUMNS = ("base_deg", "inclination_deg", "p2p_ch1_v", "p2p_ch2_v", "magnitude_v")


@dataclass(frozen=True, slots=True)
class FieldCalibration:
    radius_mm: float = SHELL_RADIUS_MM
    effective_lengths_m: tuple[float, float] = (SENSOR_LENGTH_M, SENSOR_LENGTH_M)
    gains: tuple[float, float] = (1.0, 1.0)
    polarities: tuple[int, int] = (1, 1)
    ch1_axis: str = "inclination"
    baseline_fraction: float = 0.1

    def __post_init__(self):
        for name in ("effective_lengths_m", "gains", "polarities"):
            values = tuple(getattr(self, name))
            if len(values) != 2:
                raise ValueError(f"{name} must contain exactly two channel values.")
            object.__setattr__(self, name, values)
        if not all(math.isfinite(v) and v > 0 for v in
                   (self.radius_mm, *self.effective_lengths_m, *self.gains)):
            raise ValueError("Radius, effective lengths and gains must be finite and positive.")
        if any(v not in (-1, 1) for v in self.polarities):
            raise ValueError("Channel polarities must be -1 or 1.")
        if self.ch1_axis not in ("inclination", "azimuth"):
            raise ValueError("ch1_axis must be inclination or azimuth.")
        if not 0 < self.baseline_fraction < 1:
            raise ValueError("baseline_fraction must be between zero and one.")


def run_metadata(summary: Path) -> dict:
    path = summary.parent / "resolved_config.json"
    if not path.exists():
        return {}
    with path.open(encoding="utf-8") as stream:
        result = json.load(stream)
    if not isinstance(result, dict):
        raise ValueError(f"Invalid run metadata: {path}")
    return result


def is_projected_disk(summary: Path) -> bool:
    grid = run_metadata(summary).get("loaded_config", {}).get("circular_mapping", {})
    return grid.get("projected_radius_mm") is not None


def load_calibration(summary: Path, config: Path | None = None) -> FieldCalibration:
    if config is not None:
        with config.open("rb") as stream:
            values = tomllib.load(stream)
        if "field_processing" not in values:
            raise ValueError("The processing TOML must contain [field_processing].")
        return FieldCalibration(**values["field_processing"])
    values = run_metadata(summary).get("loaded_config", {}).get("field_processing", {})
    return FieldCalibration(**values)


def project_hemisphere(base_deg, inclination_deg):
    base, inclination = np.deg2rad(base_deg), np.deg2rad(inclination_deg)
    if (not np.isfinite(base).all() or not np.isfinite(inclination).all()
            or np.any(np.abs(base) > np.pi / 2)
            or np.any(np.abs(inclination) > np.pi / 2)):
        raise ValueError("Shell projection requires finite base and inclination angles in [-90, 90] deg.")
    return np.sin(inclination) * np.cos(base), np.sin(inclination) * np.sin(base)


def field_in_fixed_frame(base_deg, inclination_deg, e1, e2):
    """Rotate inclination and perpendicular tangent components into fixed XYZ."""
    base, inclination = np.deg2rad(base_deg), np.deg2rad(inclination_deg)
    return np.stack((e1 * np.cos(inclination) * np.cos(base) - e2 * np.sin(base),
                     e1 * np.cos(inclination) * np.sin(base) + e2 * np.cos(base),
                     -e1 * np.sin(inclination)), axis=-1)


def load_points(summary: Path):
    points, positions = [], set()
    with summary.open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if not {"mode", *COLUMNS}.issubset(reader.fieldnames or []):
            raise ValueError("The CSV must contain mode, angles, CH1/CH2 p-p, and magnitude.")
        for line_number, row in enumerate(reader, start=2):
            if row["mode"] != "circular":
                raise ValueError(f"Line {line_number}: expected a circular measurement.")
            try:
                point = tuple(float(row[name]) for name in COLUMNS)
            except (TypeError, ValueError) as error:
                raise ValueError(f"Line {line_number}: invalid or missing numeric value.") from error
            if not all(math.isfinite(v) for v in point) or min(point[2:]) < 0:
                raise ValueError(f"Line {line_number}: angles must be finite and signals non-negative.")
            if point[:2] in positions:
                raise ValueError(f"Line {line_number}: duplicate angular position {point[:2]}.")
            positions.add(point[:2])
            points.append(point)
    if not points:
        raise ValueError("No completed circular measurements were found.")
    project_hemisphere(*np.asarray(points)[:, :2].T)
    return points


def load_records(summary: Path):
    points = load_points(summary)
    with summary.open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    records = []
    for point, row in zip(points, rows):
        filename = row.get("waveform_file")
        if not filename:
            raise ValueError("Waveforms were not saved. Collection requires storage.save_waveforms=true.")
        waveform = summary.parent / "waveforms" / PureWindowsPath(filename).name
        if not waveform.is_file():
            raise ValueError(f"Missing waveform: {waveform}")
        records.append((point[0], point[1], waveform))
    return records


def load_waveform(path: Path):
    with path.open(newline="", encoding="utf-8-sig") as stream:
        header = next(csv.reader(stream), [])
        columns = ("time_us", "ch1_v", "ch2_v")
        if not set(columns).issubset(header):
            raise ValueError(f"{path.name}: expected time_us, ch1_v, and ch2_v columns.")
        first = stream.readline()
        if not first:
            raise ValueError(f"{path.name}: waveform must contain at least two finite samples.")
        data = np.loadtxt(chain([first], stream), delimiter=",",
                          usecols=[header.index(c) for c in columns], ndmin=2)
    if len(data) < 2 or not np.isfinite(data).all():
        raise ValueError(f"{path.name}: waveform must contain at least two finite samples.")
    if np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError(f"{path.name}: sample times must be strictly increasing.")
    return data


def field_waveform(data, calibration: FieldCalibration | None = None):
    calibration = calibration or FieldCalibration()
    # shortcut: the first fraction must precede the pulse; use trigger-aligned baseline windows if timing changes.
    count = max(1, int(len(data) * calibration.baseline_fraction))
    baseline = np.median(data[:count, 1:], axis=0)
    scale = np.asarray(calibration.polarities) / (np.asarray(calibration.effective_lengths_m)
                                                * calibration.gains)
    return np.column_stack((data[:, 0], (data[:, 1:] - baseline) * scale))


def load_field_samples(summary: Path, time_us=None, calibration=None):
    calibration = calibration or load_calibration(summary)
    points, records = load_points(summary), load_records(summary)
    if time_us is None:
        reference = max(range(len(points)), key=lambda i: points[i][4])
        data = field_waveform(load_waveform(records[reference][2]), calibration)
        first = max(1, int(len(data) * calibration.baseline_fraction))
        peak = first + np.argmax(np.hypot(data[first:, 1], data[first:, 2]))
        time_us = float(data[peak, 0])
    if not math.isfinite(time_us):
        raise ValueError("The common waveform time must be finite.")
    samples = []
    for base, inclination, path in records:
        data = field_waveform(load_waveform(path), calibration)
        baseline_end = data[max(1, int(len(data) * calibration.baseline_fraction)) - 1, 0]
        if not data[0, 0] <= time_us <= data[-1, 0]:
            raise ValueError(f"{path.name}: common time {time_us:g} us lies outside the waveform.")
        if time_us <= baseline_end:
            raise ValueError(f"{path.name}: common time must follow the baseline window.")
        e1, e2 = (np.interp(time_us, data[:, 0], v) for v in data[:, 1:].T)
        if calibration.ch1_axis == "azimuth":
            e1, e2 = e2, e1
        samples.append((base, inclination, *field_in_fixed_frame(base, inclination, e1, e2)))
    return np.asarray(samples), time_us


def merge_positions(points):
    """Average coincident positions only after rotating signed vectors into XYZ."""
    points = np.asarray(points, dtype=float)
    x, y = project_hemisphere(*points[:, :2].T)
    positions, inverse = np.unique(np.round(np.column_stack((x, y)), 12), axis=0, return_inverse=True)
    fields = np.zeros((len(positions), 3))
    np.add.at(fields, inverse, points[:, 2:])
    fields /= np.bincount(inverse)[:, None]
    return positions, fields, inverse
