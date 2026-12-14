"""Export saved mTMS single-coil acquisitions to a MATLAB field calibration."""

from __future__ import annotations

import json
import math
from dataclasses import asdict
from pathlib import Path

import numpy as np

from .field_processing import load_calibration, load_field_samples, merge_positions, run_metadata


def export_calibration(runs, output: Path, time_us: float, config: Path | None = None):
    """Use a common buffer time and normalize channels to positive reference polarity."""
    from scipy.io import savemat

    if not math.isfinite(time_us):
        raise ValueError("The common waveform time must be finite.")
    if output.exists():
        raise FileExistsError(f"Refusing to overwrite {output}")
    if not runs:
        raise ValueError("Provide at least one single-channel acquisition.")
    entries = []
    for run in runs:
        summary = Path(run)
        if summary.is_dir():
            summary /= "summary.csv"
        metadata = run_metadata(summary).get("loaded_config", {})
        if metadata.get("pulse", {}).get("source") != "mtms_api":
            raise ValueError(f"{summary.parent}: export requires recorded mtms_api settings.")
        if config is None and "field_processing" not in metadata:
            raise ValueError("Older runs require --config with explicit [field_processing] calibration.")
        mtms = metadata.get("mtms", {})
        channel, voltage = mtms.get("channel"), mtms.get("target_voltage_v")
        if isinstance(channel, bool) or not isinstance(channel, int) or channel < 0:
            raise ValueError("Each run must record a non-negative integer mTMS channel.")
        if isinstance(voltage, bool) or not isinstance(voltage, (int, float)) or not math.isfinite(voltage) or voltage <= 0:
            raise ValueError("Each run must record a finite positive capacitor voltage.")
        if not isinstance(mtms.get("reverse_polarity"), bool):
            raise ValueError("Each run must record reverse_polarity.")
        acquisition = metadata.get("acquisition", {})
        timing = tuple(acquisition.get(key) for key in ("decimation", "trigger_delay", "trigger_source"))
        if any(v is None for v in timing):
            raise ValueError("Each run must record decimation, trigger_delay and trigger_source.")
        calibration = load_calibration(summary, config)
        geometry = (metadata.get("angular_calibration"), metadata.get("sensor_calibration"),
                    metadata.get("circular_mapping", {}).get("radial_axis", "inclination"))
        if any(v is None for v in geometry):
            raise ValueError("Each run must record angular and sensor pose calibration.")
        if entries and (timing != entries[0]["timing"] or calibration != entries[0]["calibration"]
                        or geometry != entries[0]["geometry"]):
            raise ValueError("Runs must share acquisition timing, sensor calibration and geometry.")
        points, _ = load_field_samples(summary, time_us, calibration)
        xy, field, _ = merge_positions(points)
        pos = np.column_stack((xy, np.sqrt(np.maximum(0, 1 - np.sum(xy*xy, axis=1)))))
        pos *= calibration.radius_mm / 1000
        if entries and (pos.shape != entries[0]["pos"].shape
                        or not np.allclose(pos, entries[0]["pos"], rtol=0, atol=1e-10)):
            raise ValueError("All coils must have the same measured physical positions; no extrapolation is performed.")
        if not np.isfinite(field).all() or not np.any(field):
            raise ValueError(f"Channel {channel}: no finite nonzero field at the selected phase.")
        entries.append(dict(channel=channel, voltage=voltage, reverse=mtms["reverse_polarity"],
                            timing=timing, calibration=calibration, geometry=geometry,
                            pos=pos, field=field, summary=str(summary.resolve()),
                            repetitions=acquisition.get("repetitions", 1)))
    entries.sort(key=lambda entry: entry["channel"])
    channels = [entry["channel"] for entry in entries]
    if len(set(channels)) != len(channels):
        raise ValueError("Duplicate mTMS channel: supply exactly one map per channel.")
    reference_voltage = entries[0]["voltage"]
    fields = np.stack([entry["field"] * reference_voltage / entry["voltage"]
                       * (-1 if entry["reverse"] else 1) for entry in entries], axis=2)
    provenance = dict(time_us=time_us, calibration=asdict(entries[0]["calibration"]),
                      runs=[{key: entry[key] for key in ("channel", "voltage", "reverse", "summary", "repetitions")}
                            for entry in entries],
                      note="Signed fields at common buffer time; last stored repetition; reference positive pulse polarity.")
    data = dict(pos=entries[0]["pos"], fieldData=fields, load_voltage=reference_voltage,
                radius_m=entries[0]["calibration"].radius_mm / 1000,
                channels=np.asarray(channels), provenance_json=json.dumps(provenance))
    # Exclusive creation protects existing calibrations, including when another process writes concurrently.
    with output.open("xb") as stream:
        try:
            savemat(stream, data)
        except BaseException:
            stream.close()
            output.unlink()
            raise
    return data
