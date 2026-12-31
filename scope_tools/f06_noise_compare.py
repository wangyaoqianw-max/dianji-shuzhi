"""Decode the three stopped F06 noise captures and compare a common window."""

import argparse
import csv
import json
import statistics
import struct
from pathlib import Path

FIELDS = ("ms", "adc_a", "adc_b", "adc_c", "ia_mA", "ib_mA", "ic_mA",
          "id_mA", "iq_mA", "duty_a_bp", "duty_b_bp", "duty_c_bp", "flags")


def decode(folder, group):
    metadata = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    counters = json.loads((folder / "swd_metrics.json").read_text(encoding="utf-8-sig"))
    rows = list(struct.iter_unpack("<4H5h4H", (folder / "trace.bin").read_bytes()))
    if ([row[0] for row in rows] != list(range(1, 200))
            or {row[-1] for row in rows} != {12 if group == "A" else 15}
            or metadata["test"] != f"noise-{group}"
            or metadata["stop"] != 6 or metadata["fault"]
            or counters != {"samples": 199, "late": 0, "failed": 0}):
        raise ValueError(f"{group}: invalid capture or stop state")
    with (folder / "trace.csv").open("w", encoding="utf-8", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(FIELDS)
        writer.writerows(rows)

    # Skip the 100 ms ramp and leave one sample for the published command age.
    window = [row for row in rows if 101 <= row[0] <= 199]
    result = {}
    for i, field in enumerate(FIELDS[1:-1], start=1):
        if group == "A" and field.startswith("duty_"):
            result[field] = None
            continue
        values = [row[i] for row in window]
        result[field] = {"mean": statistics.mean(values), "std": statistics.pstdev(values),
                         "peak_to_peak": max(values) - min(values)}
    return {"initial_encoder_count": metadata["initial_encoder_count"],
            "final_travel_count": metadata["final_travel_count"], "statistics": result}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("captures", nargs=3, type=Path, metavar="CAPTURE")
    args = parser.parse_args()
    report = {"window_ms": [101, 199], "samples_per_window": 99,
              "groups": {group: decode(folder, group)
                         for group, folder in zip("ABC", args.captures)}}
    args.output.write_text(json.dumps(report, indent=2), encoding="utf-8")
