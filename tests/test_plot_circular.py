import csv
from unittest.mock import Mock

import pytest
import numpy as np

from efield_control.domain import Measurement, Waveform
from efield_control.storage import CsvRunStore, MeasurementLocation
from processing.plot_circular import COLUMNS, SENSOR_LENGTH_M, load_points, main


@pytest.mark.parametrize("disk", [False, True])
def test_plot_reads_current_store_and_creates_png(tmp_path, monkeypatch, disk):
    pytest.importorskip("matplotlib")
    monkeypatch.setattr("socket.socket", Mock(side_effect=AssertionError("Hardware connection")))
    store = CsvRunStore(tmp_path, "circular", save_waveforms=False)
    if disk:
        store.write_json("resolved_config.json", {"loaded_config": {
            "circular_mapping": {"projected_radius_mm": 10, "spacing_mm": 2}}})
    measurement = Measurement.aggregate([Waveform((-1, 1), (-2, 2), 1000)])
    # Include a serpentine row and a missing grid point from an interrupted run.
    for base, inclination in ((-10, -5), (10, -5), (10, 5)):
        store.append(MeasurementLocation("circular", "point", base_deg=base,
                                         inclination_deg=inclination), measurement)
    points = load_points(store.summary_file)
    assert [point[:2] for point in points] == [(-10, -5), (10, -5), (10, 5)]
    assert points[0][2:] == (2, 4, measurement.magnitude_v)
    original_csv = store.summary_file.read_bytes()
    import matplotlib.pyplot as plt
    savefig = plt.Figure.savefig

    def inspect_plot(fig, *args, **kwargs):
        for axis, expected in zip(fig.axes[:3], (2, 4, measurement.magnitude_v)):
            np.testing.assert_allclose(axis.collections[0].get_array(), [expected / SENSOR_LENGTH_M] * 3)
            assert axis.get_xlabel() == ("x (mm)" if disk else "Base azimuth (deg)")
            if disk:
                np.testing.assert_allclose(np.linalg.norm(axis.collections[0].get_offsets(), axis=1),
                                           75 * np.sin(np.deg2rad(5)))
        assert "p-p index" in fig.axes[2].get_title()
        return savefig(fig, *args, **kwargs)

    monkeypatch.setattr(plt.Figure, "savefig", inspect_plot)
    for source in (store.run_directory, store.summary_file):
        assert main([str(source)]) == 0
        assert (store.run_directory / "circular_map.png").read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
    assert store.summary_file.read_bytes() == original_csv


@pytest.mark.parametrize("rows", [
    [],
    [("planar", 0, 0, 1, 2, 3)],
    [("circular", "", 0, 1, 2, 3)],
    [("circular", 0, 0, "nan", 2, 3)],
    [("circular", 0, 0, -1, 2, 3)],
    [("circular", 0, 0, 1, 2, 3)] * 2,
])
def test_invalid_summaries_are_rejected(tmp_path, rows):
    summary = tmp_path / "summary.csv"
    with summary.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("mode", *COLUMNS))
        writer.writerows(rows)
    with pytest.raises(ValueError):
        load_points(summary)


def test_missing_columns_are_rejected(tmp_path):
    summary = tmp_path / "summary.csv"
    summary.write_text("old_header\n1\n", encoding="utf-8")
    with pytest.raises(ValueError, match="CSV must contain"):
        load_points(summary)
