"""Exercise signed acquisition-to-calibration conversion without any hardware."""

import json
from dataclasses import asdict
from unittest.mock import Mock

import numpy as np
import pytest
loadmat = pytest.importorskip("scipy.io").loadmat

from efield_control.domain import Measurement, Waveform
from efield_control.field_processing import FieldCalibration, field_waveform, load_field_samples
from efield_control.storage import CsvRunStore, MeasurementLocation
from efield_control.targeting import export_calibration
from processing.export_targeting_calibration import main


def make_run(root, channel=0, coordinates=((0, 0), (0, 30), (90, 30))):
    store = CsvRunStore(root, f"coil{channel}")
    voltage = 20 * (channel + 1)
    reverse = bool(channel % 2)
    amplitude = (channel + 1) * voltage / 20 * (-1 if reverse else 1)
    shape = np.zeros(20)
    shape[4], shape[8], shape[10] = 2, 1, -0.5
    for base, inclination in coordinates:
        waveform = Waveform(tuple(.2 + .00574 * amplitude * shape),
                            tuple(-.1 - .00574 * 2 * amplitude * shape), 1_000_000)
        store.append(MeasurementLocation("circular", "test", base_deg=base, inclination_deg=inclination),
                     Measurement.aggregate([waveform]))
    metadata = dict(pulse=dict(source="mtms_api"),
                    mtms=dict(channel=channel, target_voltage_v=voltage, reverse_polarity=reverse),
                    acquisition=dict(decimation=8, trigger_delay=0, trigger_source="EXT_PE", repetitions=1),
                    field_processing=asdict(FieldCalibration()),
                    angular_calibration=dict(calibration_id="test-stage"),
                    sensor_calibration=dict(calibration_id="test-pose"))
    store.write_json("resolved_config.json", dict(loaded_config=metadata))
    return store


def test_export_five_coils_keeps_signed_phase_normalizes_voltage_and_polarity(tmp_path, monkeypatch):
    monkeypatch.setattr("socket.socket", Mock(side_effect=AssertionError("Hardware")))
    stores = [make_run(tmp_path, i) for i in range(5)]
    output = tmp_path / "calibration.mat"
    assert main([*[str(s.run_directory) for s in reversed(stores)], "--time-us", "8", "--output", str(output)]) == 0
    data = loadmat(output, simplify_cells=True)
    assert data["fieldData"].shape == (3, 3, 5)
    np.testing.assert_array_equal(data["channels"], np.arange(5))
    assert data["load_voltage"] == 20
    np.testing.assert_allclose(np.linalg.norm(data["pos"], axis=1), .075)
    # Explicit 8 us must be used for every coil, even though every waveform peaks at 4 us.
    np.testing.assert_allclose(data["fieldData"][0, :, 0], [1, -2, 0])
    for i in range(5):
        np.testing.assert_allclose(data["fieldData"][:, :, i], data["fieldData"][:, :, 0] * (i+1), atol=1e-12)
    assert json.loads(data["provenance_json"])["time_us"] == 8
    original = output.read_bytes()
    with pytest.raises(FileExistsError):
        export_calibration([stores[0].run_directory], output, 8)
    assert output.read_bytes() == original


@pytest.mark.parametrize("problem", ["duplicate", "positions", "timing", "voltage", "source", "geometry",
                                     "radial_axis", "missing_calibration"])
def test_export_rejects_incompatible_maps_without_creating_output(tmp_path, problem):
    first = make_run(tmp_path, 0)
    second = make_run(tmp_path, 1, coordinates=((0, 0),) if problem == "positions" else ((0, 0), (0, 30), (90, 30)))
    path = second.run_directory / "resolved_config.json"
    meta = json.loads(path.read_text())
    config = meta["loaded_config"]
    if problem == "duplicate": config["mtms"]["channel"] = 0
    if problem == "timing": config["acquisition"]["trigger_delay"] = 1
    if problem == "voltage": config["mtms"]["target_voltage_v"] = float("nan")
    if problem == "source": config["pulse"]["source"] = "serial"
    if problem == "geometry": config["sensor_calibration"]["calibration_id"] = "moved"
    if problem == "radial_axis": config["circular_mapping"] = {"radial_axis": "base"}
    if problem == "missing_calibration": del config["field_processing"]
    path.write_text(json.dumps(meta))
    output = tmp_path / "invalid.mat"
    with pytest.raises(ValueError):
        export_calibration([first.run_directory, second.run_directory], output, 8)
    assert not output.exists()


def test_shared_processing_applies_individual_gains_wiring_signs_and_channel_axes(tmp_path):
    store = make_run(tmp_path)
    calibration = FieldCalibration(radius_mm=70, effective_lengths_m=(.01, .02),
                                   gains=(2, 4), polarities=(-1, 1), ch1_axis="azimuth")
    sample = np.tile([0, .2, -.3], (20, 1)).astype(float)
    sample[:, 0] = np.arange(20)
    sample[8, 1:] += [.06, .32]
    fields = field_waveform(sample, calibration)
    np.testing.assert_allclose(fields[8], [8, -3, 4])
    waveform = store.waveform_directory / "waveform_00001.csv"
    np.savetxt(waveform, sample, delimiter=",", header="time_us,ch1_v,ch2_v", comments="")
    points, _ = load_field_samples(store.summary_file, 8, calibration)
    np.testing.assert_allclose(points[0, 2:], [4, -3, 0])
    with pytest.raises(ValueError, match="baseline"):
        load_field_samples(store.summary_file, 0, calibration)


@pytest.mark.parametrize("values", [dict(radius_mm=0), dict(gains=[1]), dict(gains=[1,float("nan")]),
                                   dict(polarities=[0,1]), dict(ch1_axis="x"), dict(baseline_fraction=1)])
def test_invalid_sensor_calibration_is_rejected(values):
    with pytest.raises(ValueError):
        FieldCalibration(**values)


def test_export_old_runs_accepts_explicit_processing_calibration(tmp_path):
    store = make_run(tmp_path)
    path = store.run_directory / "resolved_config.json"
    metadata = json.loads(path.read_text())
    del metadata["loaded_config"]["field_processing"]
    path.write_text(json.dumps(metadata))
    config = tmp_path / "processing.toml"
    config.write_text('[field_processing]\nradius_mm = 70\n')
    data = export_calibration([store.run_directory], tmp_path / "old.mat", 8, config)
    np.testing.assert_allclose(np.linalg.norm(data["pos"], axis=1), .07)


def test_config_records_processing_calibration_in_run_metadata():
    from efield_control.configuration import load_project_config
    config = load_project_config(environ={})
    assert config.to_dict()["field_processing"] == asdict(FieldCalibration())
