import csv
from unittest.mock import Mock

import numpy as np
import pytest

from efield_control.domain import Measurement, Waveform
from efield_control.storage import CsvRunStore, MeasurementLocation
from processing.plot_circular import SENSOR_LENGTH_M, field_in_fixed_frame
from processing.plot_circular_waveforms import (
    field_waveform, load_field_samples, load_records, load_waveform, main,
)


def pulse_waveform(e1=3, e2=4, sample_rate_hz=1_000_000):
    shape = np.zeros(20)
    shape[8], shape[10] = 1, -0.5
    return Waveform(tuple(0.2 + SENSOR_LENGTH_M * e1 * shape),
                    tuple(-0.1 + SENSOR_LENGTH_M * e2 * shape), sample_rate_hz)


@pytest.mark.parametrize("include_center", [False, True])
def test_waveform_overlay_uses_real_times_colors_and_instantaneous_magnitude(
    tmp_path, monkeypatch, include_center,
):
    pytest.importorskip("matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    monkeypatch.setattr("socket.create_connection", Mock(side_effect=AssertionError("Hardware")))
    store = CsvRunStore(tmp_path, "circular")
    coordinates = [(0, 20), (90, 20), (0, -40), (30, 0)]
    if include_center:
        coordinates.append((0, 0))
    measurement = Measurement.aggregate([pulse_waveform()])
    for base, inclination in coordinates:
        store.append(MeasurementLocation("circular", "point", base_deg=base,
                                         inclination_deg=inclination), measurement)
    # Exercise copied runs with Windows paths in otherwise portable CSV metadata.
    with store.summary_file.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    with store.summary_file.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=CsvRunStore.SUMMARY_FIELDS)
        writer.writeheader()
        for index, row in enumerate(rows, start=1):
            row["waveform_file"] = f"C:\\old_run\\waveforms\\waveform_{index:05d}.csv"
            writer.writerow(row)
    assert len(load_records(store.summary_file)) == len(coordinates)

    savefig = plt.Figure.savefig
    observed = []

    def inspect_plot(fig, *args, **kwargs):
        ch1, ch2, magnitude, key = fig.axes
        assert len(ch1.lines) == len(ch2.lines) == len(magnitude.lines) == len(coordinates)
        assert len(key.collections) == len(coordinates)
        for first, second, combined in zip(ch1.lines, ch2.lines, magnitude.lines):
            np.testing.assert_array_equal(first.get_xdata(), np.arange(20))
            np.testing.assert_allclose(first.get_ydata()[[0, 8, 10]], [0, 3, -1.5])
            np.testing.assert_allclose(second.get_ydata()[[0, 8, 10]], [0, 4, -2])
            np.testing.assert_allclose(combined.get_ydata()[[0, 8, 10]], [0, 5, 2.5])
            assert first.get_color() == second.get_color() == combined.get_color()
        assert len({str(line.get_color()) for line in ch1.lines}) == 4
        assert any(line.get_label() == "(0, 0) deg" for line in ch1.lines) == include_center
        center_lines = [line for line in ch1.lines if line.get_label().endswith(", 0) deg")]
        assert len(center_lines) == (2 if include_center else 1)
        assert all(line.get_color() == "black" for line in center_lines)
        assert all(line.get_linewidth() > ch1.lines[0].get_linewidth() for line in center_lines)
        assert ch1.get_ylabel() == "V/m"
        assert key.get_xlabel() == "x (mm)"
        observed.append(True)
        return savefig(fig, *args, **kwargs)

    monkeypatch.setattr(plt.Figure, "savefig", inspect_plot)
    assert main([str(store.run_directory)]) == 0
    assert observed == [True]
    assert (store.run_directory / "circular_waveforms.png").read_bytes().startswith(b"\x89PNG\r\n\x1a\n")


def test_common_phase_keeps_sign_and_uses_time_instead_of_sample_index(tmp_path):
    store = CsvRunStore(tmp_path, "circular")
    store.append(MeasurementLocation("circular", "reference", base_deg=0, inclination_deg=0),
                 Measurement.aggregate([pulse_waveform()]))
    # A faster capture has its pulse at 4 us, so its sample at the reference time 8 us is zero.
    store.append(MeasurementLocation("circular", "faster", base_deg=90, inclination_deg=0),
                 Measurement.aggregate([pulse_waveform(1, -2, sample_rate_hz=2_000_000)]))
    points, time_us = load_field_samples(store.summary_file)
    assert time_us == 8
    np.testing.assert_allclose(points[:, 2:], [[3, 4, 0], [0, 0, 0]], atol=1e-12)
    points, time_us = load_field_samples(store.summary_file, 4)
    np.testing.assert_allclose(points[1, 2:], [2, 1, 0], atol=1e-12)
    for invalid in (float("nan"), -1, 100):
        with pytest.raises(ValueError, match="finite|outside"):
            load_field_samples(store.summary_file, invalid)


def test_local_baseline_calibration_does_not_modify_input():
    data = np.array([[0, 0.2, -0.1], [1, 0.2 + SENSOR_LENGTH_M, -0.1 - 2*SENSOR_LENGTH_M]])
    original = data.copy()
    field = field_waveform(data)
    np.testing.assert_allclose(field, [[0, 0, 0], [1, 1, -2]])
    np.testing.assert_array_equal(data, original)


def test_basis_rotation_preserves_norm_tangency_and_polarity():
    field = field_in_fixed_frame(np.array([0, 90, 0]), np.array([0, 0, 60]),
                                 np.array([3, 3, 6]), np.array([4, 4, -2]))
    np.testing.assert_allclose(field, [[3, 4, 0], [-4, 3, 0], [3, -2, -3*np.sqrt(3)]], atol=1e-12)
    np.testing.assert_allclose(np.linalg.norm(field, axis=1), [5, 5, np.sqrt(40)])
    assert np.dot(field[2], [np.sqrt(3)/2, 0, 0.5]) == pytest.approx(0)
    np.testing.assert_allclose(field_in_fixed_frame(0, 0, 3, -4), [3, -4, 0])


@pytest.mark.parametrize("rows", [
    [], [(0, 1, 2)], [(0, "nan", 1)], [(0, 1, 2), (0, 3, 4)], [(1, 1, 2), (0, 3, 4)],
])
def test_invalid_waveform_samples_are_rejected(tmp_path, rows):
    path = tmp_path / "waveform.csv"
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("time_us", "ch1_v", "ch2_v"))
        writer.writerows(rows)
    with pytest.raises(ValueError):
        load_waveform(path)


def test_missing_or_unsaved_waveforms_are_reported(tmp_path):
    store = CsvRunStore(tmp_path, "circular", save_waveforms=False)
    store.append(MeasurementLocation("circular", "center", base_deg=0, inclination_deg=0),
                 Measurement.aggregate([Waveform((1, 2), (3, 4), 1000)]))
    with pytest.raises(ValueError, match="Waveforms were not saved"):
        load_records(store.summary_file)
    with store.summary_file.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    rows[0]["waveform_file"] = "waveform_00001.csv"
    with store.summary_file.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=CsvRunStore.SUMMARY_FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    with pytest.raises(ValueError, match="Missing waveform"):
        load_records(store.summary_file)
