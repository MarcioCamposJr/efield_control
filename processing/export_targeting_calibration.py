"""Export circular mTMS runs to a signed XYZ calibration; no hardware is opened."""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from efield_control.targeting import export_calibration


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="+", type=Path, help="One circular run folder per mTMS channel")
    parser.add_argument("--output", required=True, type=Path, help="New MATLAB .mat calibration")
    parser.add_argument("--time-us", required=True, type=float, help="Common phase in us from buffer start, after baseline")
    parser.add_argument("--config", type=Path, help="Processing TOML; required for runs without recorded field calibration")
    args = parser.parse_args(argv)
    try:
        data = export_calibration(args.runs, args.output, args.time_us, args.config)
    except ImportError:
        parser.error('Export requires scipy: install the existing analysis extra.')
    except (OSError, ValueError, TypeError, csv.Error) as error:
        parser.error(str(error))
    print(f"Saved {args.output}: {len(data['pos'])} measured positions, channels {data['channels'].tolist()}, "
          f"reference voltage {data['load_voltage']:g} V. Last stored repetition is used.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
