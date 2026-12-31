"""Decode a stopped F06 ±250 mA rotor trace read through SWD."""

import argparse
import csv
import json
import math
import struct
from pathlib import Path
from statistics import mean


def decode(folder):
    run = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    timing = json.loads((folder / "swd_metrics.json").read_text(encoding="utf-8-sig"))
    records = list(struct.iter_unpack("<HH6hHHI", (folder / "trace.bin").read_bytes()))
    if len(records) != timing["samples"] or not records:
        raise ValueError("trace count mismatch")
    target = round(1000 * run["iq_target_A"])
    sign = 1 if target > 0 else -1
    origin = run["initial_encoder_count"]
    rows = [
        {"ms": ms, "raw_count": raw, "motor_angle_rad": raw * math.tau / 16384,
         "travel_count": (raw - origin + 8192) % 16384 - 8192,
         "motor_speed_rad_s": speed / 1000, "id_target_mA": 0, "iq_target_mA": iq_ref,
         "id_mA": id_ma, "iq_mA": iq_ma, "ud_mV": ud, "uq_mV": uq, "bus_mV": bus,
         "execution_cycles": cycles, "execution_us": cycles / 170, "pwm_commits": commits}
        for ms, raw, speed, iq_ref, id_ma, iq_ma, ud, uq, bus, cycles, commits in records
    ]
    with (folder / "trace.csv").open("x", encoding="utf-8", newline="") as out:
        writer = csv.DictWriter(out, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    gaps = [b["ms"] - a["ms"] for a, b in zip(rows, rows[1:])]
    result = {
        "target_mA": target, "initial_encoder_count": origin, "stop": run["stop"],
        "fault": run["fault"], **timing, "first_ms": rows[0]["ms"], "last_ms": rows[-1]["ms"],
        "contiguous_1khz": bool(gaps) and all(gap == 1 for gap in gaps),
        "peak_travel_count": max(abs(row["travel_count"]) for row in rows),
        "final_travel_count": run["final_travel_count"],
        "peak_iq_along_target_mA": max(sign * row["iq_mA"] for row in rows),
        "first_90_percent_ms_during_ramp_test": next(
            (row["ms"] for row in rows if sign * row["iq_mA"] >= 0.9 * abs(target)), None),
        "max_sampled_execution_us": max(row["execution_us"] for row in rows),
        "bus_range_mV": [min(row["bus_mV"] for row in rows), max(row["bus_mV"] for row in rows)],
    }
    tail = [row for row in rows if 200 <= row["ms"] < 250]
    if len(tail) == 50 and result["contiguous_1khz"] and run["stop"] == 6 and not run["fault"]:
        iq = mean(row["iq_mA"] for row in tail)
        result.update(last_50ms_iq_mA=iq, last_50ms_iq_magnitude_error_mA=sign * iq - abs(target),
                      last_50ms_id_mA=mean(row["id_mA"] for row in tail),
                      last_50ms_peak_abs_id_mA=max(abs(row["id_mA"]) for row in tail))
    with (folder / "trace_metrics.json").open("x", encoding="utf-8") as out:
        json.dump(result, out, indent=2)
    print(json.dumps(result))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("capture", type=Path, nargs="+")
    for capture in parser.parse_args().capture:
        decode(capture)
