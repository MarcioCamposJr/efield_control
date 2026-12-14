import subprocess
import sys
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest

from efield_control.domain import Measurement, Waveform
from efield_control.storage import CsvRunStore, MeasurementLocation
from processing.plot_circular import SENSOR_LENGTH_M
from processing.plot_circular_shell import (
    interpolate_shell, main, merge_positions, project_hemisphere, sparse_vector_indices,
)


def pulse_waveform(e1=3, e2=4):
    shape = np.zeros(20)
    shape[8], shape[10] = 1, -0.5
    return Waveform(tuple(0.2 + SENSOR_LENGTH_M * e1 * shape),
                    tuple(-0.1 + SENSOR_LENGTH_M * e2 * shape), 1_000_000)


def test_axial_base_keeps_center_fixed_and_tilt_reaches_rim():
    x, y = project_hemisphere([-90, -45, 0, 45, 90], [0, 0, 0, 0, 0])
    np.testing.assert_allclose(x, 0)
    np.testing.assert_allclose(y, 0)
    x, y = project_hemisphere([0, 90, 0, 45], [90, 90, -90, 30])
    np.testing.assert_allclose(x, [1, 0, -1, np.sqrt(0.125)], atol=1e-15)
    np.testing.assert_allclose(y, [0, 1, 0, np.sqrt(0.125)], atol=1e-15)
    assert np.all(x*x + y*y <= 1 + 1e-15)


@pytest.mark.parametrize("base,inclination", [
    (91, 0), (-91, 0), (0, 91), (0, -91), (float("nan"), 0), (0, float("inf")),
])
def test_projection_rejects_invalid_or_hidden_angles(base, inclination):
    with pytest.raises(ValueError, match=r"\[-90, 90\]"):
        project_hemisphere([base], [inclination])


def test_coincident_positions_merge_fixed_vectors_including_center_and_seam():
    points = np.array([[0, 0, 3, 4, 0], [90, 0, 5, 4, 0],
                       [90, 30, 1, 2, 3], [-90, -30, 3, 2, 3]])
    positions, fields, inverse = merge_positions(points)
    np.testing.assert_allclose(positions, [[0, 0], [0, 0.5]])
    np.testing.assert_allclose(fields, [[4, 4, 0], [2, 2, 3]])
    np.testing.assert_array_equal(inverse, [0, 0, 1, 1])


def test_interpolation_masks_physical_hull_and_computes_norm_after_tangent_projection():
    pytest.importorskip("matplotlib")
    points = np.array([[0, 0, 3, 4, 0], [0, 60, 1.5, 4, -1.5*np.sqrt(3)],
                       [90, 60, -4, 1.5, -1.5*np.sqrt(3)]])
    x, y, signals = interpolate_shell(points)
    assert all(signal.mask[-1, -1] for signal in signals)
    for signal, values in zip(signals, ([3, 1.5, -4], [4, 4, 1.5], [5, 5, 5])):
        np.testing.assert_allclose(signal[[0, 0, -1], [0, -1, 0]], values)
    # The physical midpoint of the two outer vertices is interpolated in XYZ.
    normal = np.array([np.sqrt(3)/4, np.sqrt(3)/4, np.sqrt(0.625)])
    expected = (points[1, 2:] + points[2, 2:]) / 2
    expected -= np.dot(expected, normal) * normal
    np.testing.assert_allclose([s[120, 120] for s in signals],
                               [expected[0], expected[1], np.linalg.norm(expected)])
    assert x[0, 0] == y[0, 0] == 0


@pytest.mark.parametrize("bases", [(-35, 0, 35), (0, 20, 35)])
def test_partial_scan_does_not_interpolate_unmeasured_angular_sectors(bases):
    pytest.importorskip("matplotlib")
    points = [(base, tilt, 1, 2, 3) for base in bases for tilt in (-35, 0, 35)]
    x, y, signals = interpolate_shell(points)
    center_column = np.argmin(np.abs(x[0]))
    center_row = np.argmin(np.abs(y[:, 0]))
    upper_row = np.argmin(np.abs(y[:, 0] - 0.2))
    right_column = np.argmin(np.abs(x[0] - 0.3))
    left_column = np.argmin(np.abs(x[0] + 0.3))
    for signal in signals:
        assert signal.mask[upper_row, center_column]
        assert not signal.mask[center_row, center_column]
        assert not signal.mask[center_row, right_column]
        assert not signal.mask[center_row, left_column]


@pytest.mark.parametrize("tilts", [(30, 60), (-60, -30)])
def test_scan_without_zero_inclination_does_not_fill_the_unmeasured_center(tilts):
    pytest.importorskip("matplotlib")
    points = [(base, tilt, 1, 2, 3) for base in (-90, 0, 90) for tilt in tilts]
    x, y, signals = interpolate_shell(points)
    center_row = np.argmin(np.abs(y[:, 0]))
    center_column = np.argmin(np.abs(x[0]))
    outer_column = np.argmax(np.abs(x[0]))
    for signal in signals:
        assert signal.mask[center_row, center_column]
        assert not signal.mask[center_row, outer_column]
        assert not signal.mask[0, center_column]
        assert not signal.mask[-1, center_column]


@pytest.mark.parametrize("coordinates", [[(0, 0)], [(0, 0), (0, 10)],
                                         [(-90, 0), (0, 0), (90, 0)],
                                         [(-45, 30), (0, 30), (45, 30)]])
def test_interpolation_requires_angular_and_physical_area(coordinates):
    pytest.importorskip("matplotlib")
    assert interpolate_shell([(*position, 1, 2, 3) for position in coordinates]) is None


def test_dense_scan_arrows_remain_spaced_on_screen():
    base, inclination = np.meshgrid(np.linspace(-90, 90, 101), np.linspace(-90, 90, 101))
    x, y = project_hemisphere(base.ravel(), inclination.ravel())
    indices = sparse_vector_indices(x, y)
    distances = np.hypot(x[indices, None] - x[indices], y[indices, None] - y[indices])
    np.fill_diagonal(distances, np.inf)
    assert distances.min() >= 0.2
    assert 10 < len(indices) < 150


def test_projected_disk_interpolation_has_no_gap_at_azimuth_seam():
    pytest.importorskip("matplotlib")
    from efield_control.configuration import CircularMappingConfig
    from efield_control.mapping import projected_disk

    grid = CircularMappingConfig(projected_radius_mm=10, spacing_mm=10)
    points = [(p.base_deg, p.inclination_deg, 1, 2, 3) for p in projected_disk(grid, 75)]
    x, y, signals = interpolate_shell(points, projected_disk=True)
    for signal in signals:
        assert not signal.mask[np.hypot(x, y) < 0.1].any()
        assert signal.mask[0, 0]


def test_shell_uses_signed_common_phase_rotates_arrows_and_preserves_files(tmp_path, monkeypatch):
    pytest.importorskip("matplotlib")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    monkeypatch.setattr("socket.socket", Mock(side_effect=AssertionError("Hardware connection")))
    store = CsvRunStore(tmp_path, "circular")
    for base, inclination in [(0, 0), (0, 60), (90, 60)]:
        store.append(MeasurementLocation("circular", "point", base_deg=base,
                                         inclination_deg=inclination),
                     Measurement.aggregate([pulse_waveform()]))
    original_files = {path: path.read_bytes() for path in store.run_directory.rglob("*.csv")}
    savefig = plt.Figure.savefig
    observed = []

    def inspect_plot(fig, *args, **kwargs):
        axes = fig.axes[:3]
        for panel, (axis, values) in enumerate(zip(
            axes, ([3, 1.5, -4], [4, 4, 1.5], [5, 5, 5]),
        )):
            assert len(axis.collections) == (2 if panel == 2 else 1)
            mesh = axis.collections[0]
            image = mesh.get_array()
            np.testing.assert_allclose(image[[0, 0, -1], [0, -1, 0]], values, atol=1e-12)
            np.testing.assert_allclose(mesh.get_coordinates()[[0, 0, -1], [0, -1, 0]],
                                       [[0, 0], [75*np.sqrt(0.75), 0], [0, 75*np.sqrt(0.75)]],
                                       atol=1e-12)
            assert mesh.get_clip_path() is not None
            assert axis.get_aspect() == 1
            assert axis.patches[0].radius == 75
        arrows = axes[-1].collections[1]
        np.testing.assert_allclose(arrows.U, [3, -4, 1.5])
        np.testing.assert_allclose(arrows.V, [4, 1.5, 4])
        assert arrows.get_clip_path() is not None
        assert "includes E_z" in axes[-1].get_title()
        observed.append(True)
        return savefig(fig, *args, **kwargs)

    monkeypatch.setattr(plt.Figure, "savefig", inspect_plot)
    for source in (store.run_directory, store.summary_file):
        assert main([str(source)]) == 0
        assert (store.run_directory / "circular_shell.png").read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    assert observed == [True, True]
    assert all(path.read_bytes() == content for path, content in original_files.items())
    assert plt.get_fignums() == []


@pytest.mark.parametrize("zero", [False, True])
def test_rotated_center_captures_collapse_to_one_position(tmp_path, monkeypatch, capsys, zero):
    pytest.importorskip("matplotlib")
    import matplotlib.pyplot as plt

    store = CsvRunStore(tmp_path, "circular")
    for base, components in [(0, (3, 4)), (90, (4, -3))]:
        waveform = pulse_waveform(*((0, 0) if zero else components))
        store.append(MeasurementLocation("circular", "point", base_deg=base, inclination_deg=0),
                     Measurement.aggregate([waveform]))
    savefig = plt.Figure.savefig

    def inspect_plot(fig, *args, **kwargs):
        axis = fig.axes[2]
        assert len(axis.collections) == (1 if zero else 2)
        np.testing.assert_allclose(axis.collections[0].get_offsets(), [[0, 0]])
        np.testing.assert_allclose(axis.collections[0].get_array(), [0 if zero else 5])
        if not zero:
            np.testing.assert_allclose(axis.collections[1].U, [3])
            np.testing.assert_allclose(axis.collections[1].V, [4])
        return savefig(fig, *args, **kwargs)

    monkeypatch.setattr(plt.Figure, "savefig", inspect_plot)
    assert main([str(store.run_directory)]) == 0
    assert "Interpolation skipped" in capsys.readouterr().out


def test_shell_reports_missing_waveforms_and_invalid_csv(tmp_path, capsys):
    summary = tmp_path / "summary.csv"
    summary.write_text("old_header\n1\n", encoding="utf-8")
    with pytest.raises(SystemExit) as error:
        main([str(summary)])
    assert error.value.code == 2
    assert "CSV must contain" in capsys.readouterr().err
    store = CsvRunStore(tmp_path, "circular", save_waveforms=False)
    store.append(MeasurementLocation("circular", "point", base_deg=0, inclination_deg=0),
                 Measurement.aggregate([pulse_waveform()]))
    with pytest.raises(SystemExit) as error:
        main([str(store.run_directory)])
    assert error.value.code == 2
    assert "Waveforms were not saved" in capsys.readouterr().err
    assert not (store.run_directory / "circular_shell.png").exists()


def test_shell_example_can_be_launched_from_another_directory(tmp_path):
    script = Path(__file__).resolve().parents[1] / "processing/plot_circular_shell.py"
    result = subprocess.run([sys.executable, "-B", str(script), "--help"], cwd=tmp_path,
                            capture_output=True, text=True, timeout=15)
    assert result.returncode == 0, result.stderr
    assert "Orthographic" in result.stdout
    assert "--time-us" in result.stdout
