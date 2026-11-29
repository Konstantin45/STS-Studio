"""Replay the bench recordings locally. No device access or firmware updates."""
import csv
import io
import json
from pathlib import Path
import sys
import zipfile
from collections import defaultdict

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from calibration import motor_model, output_map, rotor_map, shaft_report


def replay():
    with zipfile.ZipFile(ROOT/"demo"/"calibration-recordings.zip") as archive:
        def load(name):
            with archive.open(name) as raw, io.TextIOWrapper(raw, encoding="ascii") as text:
                return list(csv.DictReader(text))
        turns = [load(f"output-{i}.csv") for i in (1, 2)]
        output = [output_map(turns[i], turns[1-i]) for i in range(2)]
        passes = [load(f"pass-{i}.csv") for i in range(1, 5)]
        active = [[int(r["force"]),int(r["friction"])] for r in load("active-rotor.csv")]
        rotor = [rotor_map(passes[:i]+passes[i+1:], p, active_knots=active) for i,p in enumerate(passes)]
        repeats = [defaultdict(list),defaultdict(list)]
        for row in load("drive.csv"):
            repeats[int(row["repeat"])][int(row["level"])].append(row)
        drive = motor_model(*repeats)
    with (ROOT/"demo"/"return-trace.csv").open(newline="") as f:
        trace = shaft_report(csv.DictReader(f))
    return dict(return_samples=trace["samples"], drive_validation=drive["validation"],
                output_folds=[{k:v for k,v in fold.items() if k != "knots_counts"} for fold in output],
                rotor_folds=[{k:v for k,v in fold.items() if k != "knots"} for fold in rotor])


if __name__ == "__main__":
    print(json.dumps(replay(), indent=2, allow_nan=False))
