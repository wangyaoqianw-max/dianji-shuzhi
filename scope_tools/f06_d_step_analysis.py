"""Decode unfiltered F06 D-step SWD captures and compare independent runs."""

import argparse
import csv
import json
import math
import struct
from pathlib import Path
from statistics import mean, pstdev

RECORD = struct.Struct("<HH6hHHI")
BASELINE = dict(id_kp=725, id_ki=1382300, iq_kp=725, iq_ki=1382300)
REPEAT_METRICS = ("rise_ms", "overshoot_pct", "tail_error_mA", "tail_std_mA",
                  "tail_pp_mA", "settling_raw_ms", "settling_block_mean_ms",
                  "iq_peak_abs_mA", "iq_rms_mA", "iq_tail_mean_mA")


def analyze(folder, *, allow_missing_first=False):
    run = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    swd = json.loads((folder / "swd_metrics.json").read_text(encoding="utf-8-sig"))
    if run["test"] != "D-step" or run["id_target_A"] not in (0.5, 0.75) or run["iq_target_A"] != 0:
        raise ValueError(f"{folder}: expected a supported D-step")
    target = round(run["id_target_A"] * 1000)
    increment = target - 100
    origin = run["initial_encoder_count"]
    rows = []
    for ms, raw, speed, ref, id_ma, iq_ma, ud, uq, bus, cycles, commits in RECORD.iter_unpack(
            (folder / "trace.bin").read_bytes()):
        rows.append(dict(ms=ms, raw_count=raw, travel_count=(raw - origin + 8192) % 16384 - 8192,
                         motor_speed_mrad_s=speed, id_target_mA=ref, iq_target_mA=0,
                         id_mA=id_ma, iq_mA=iq_ma, ud_mV=ud, uq_mV=uq, bus_mV=bus,
                         dq_voltage_utilization=math.hypot(ud, uq) * math.sqrt(3) / bus if bus else None,
                         execution_cycles=cycles, pwm_commits=commits))
    first_ms = 2 if allow_missing_first and len(rows) == 198 else 1
    if len(rows) != swd["samples"] or [row["ms"] for row in rows] != list(range(first_ms, 200)):
        raise ValueError(f"{folder}: expected all 199 consecutive 1 kHz samples")
    step = next((row["ms"] for row in rows if row["id_target_mA"] == target), None)
    if (step not in (100, 101)
            or any(row["id_target_mA"] != 100 for row in rows if 60 <= row["ms"] < step)
            or any(row["id_target_mA"] != target for row in rows if row["ms"] >= step)):
        raise ValueError(f"{folder}: unexpected D-step reference")
    after = rows[step - first_ms:]
    times = [row["ms"] - step for row in after]
    ids = [row["id_mA"] for row in after]
    iqs = [row["iq_mA"] for row in after]
    t10 = next((time for time, value in zip(times, ids) if value >= 100 + 0.1 * increment), None)
    t90 = next((time for time, value in zip(times, ids) if value >= 100 + 0.9 * increment), None)
    # A settling time needs at least 20 ms of in-band observations through the end.
    outside = max((time for time, value in zip(times, ids) if abs(value - target) > 20), default=-1)
    blocks = [ids[i:i + 5] for i in range(0, len(ids) - 4, 5)]
    last_block_out = max((i for i, block in enumerate(blocks) if abs(mean(block) - target) > 20), default=-1)
    tail = ids[-25:]
    result = dict(capture=str(folder.resolve()), target_mA=target, applied_pi_fixed=run.get("applied_pi_fixed"),
                  initial_encoder_count=origin, initial_motor_angle_rad=origin * math.tau / 16384,
                  initial_electrical_angle_rad=run.get("initial_electrical_angle_rad"),
                  initial_bus_V=run.get("initial_bus_V"), bus_range_mV=[min(row["bus_mV"] for row in rows),
                                                                        max(row["bus_mV"] for row in rows)],
                  step_ms=step, t10_ms=t10, t90_ms=t90,
                  rise_ms=t90 - t10 if t90 is not None else None,
                  peak_id_mA=max(ids), peak_id_ms=times[ids.index(max(ids))],
                  overshoot_pct=100 * (max(ids) - target) / increment,
                  pre_step_mean_mA=mean(row["id_mA"] for row in rows if 60 <= row["ms"] < step),
                  tail_mean_mA=mean(tail), tail_error_mA=mean(tail) - target,
                  tail_std_mA=pstdev(tail), tail_pp_mA=max(tail) - min(tail),
                  settling_raw_ms=outside + 1 if times[-1] - outside >= 20 else None,
                  settling_block_mean_ms=(last_block_out + 1) * 5 if len(blocks) - last_block_out > 4 else None,
                  iq_peak_abs_mA=max(map(abs, iqs)), iq_rms_mA=math.sqrt(mean(iq**2 for iq in iqs)),
                  iq_tail_mean_mA=mean(iqs[-25:]), iq_tail_std_mA=pstdev(iqs[-25:]),
                  peak_travel_count=max(abs(row["travel_count"]) for row in rows),
                  final_travel_count=run["final_travel_count"], stop=run["stop"], fault=run["fault"],
                  pwm_late_delta=swd["pwm_late_delta"], encoder_failed_delta=swd["encoder_failed_delta"],
                  peak_dq_voltage_utilization=max(row["dq_voltage_utilization"] for row in rows
                                                 if row["dq_voltage_utilization"] is not None),
                  voltage_limit_active=None)
    result["eligible_baseline"] = (result["applied_pi_fixed"] == BASELINE and run["stop"] == 6
                                   and not any(result[key] for key in ("fault", "pwm_late_delta",
                                                                        "encoder_failed_delta")))
    return rows, result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path, nargs="+")
    parser.add_argument("--write-csv", action="store_true", help="export a new d_step_raw.csv per capture")
    parser.add_argument("--repeatability", action="store_true", help="require three eligible baseline captures")
    args = parser.parse_args()
    captures = [folder.resolve() for folder in args.captures]
    if len(set(captures)) != len(captures):
        parser.error("each capture directory must be distinct")
    decoded = [analyze(folder) for folder in captures]
    results = [result for _, result in decoded]
    report = {"runs": results}
    if args.repeatability:
        if (len(results) != 3 or len({result["target_mA"] for result in results}) != 1
                or not all(result["eligible_baseline"] for result in results)):
            parser.error("repeatability requires three complete baseline captures with gain readback and no faults")
        repeatability = {}
        for key in REPEAT_METRICS:
            values = [result[key] for result in results if result[key] is not None]
            repeatability[key] = {"valid_count": len(values), "mean": mean(values) if values else None,
                                  "std": pstdev(values) if len(values) > 1 else None,
                                  "range": max(values) - min(values) if len(values) > 1 else None}
        report["repeatability"] = repeatability
    if args.write_csv:
        for folder, (rows, _) in zip(captures, decoded):
            with (folder / "d_step_raw.csv").open("x", encoding="utf-8", newline="") as out:
                writer = csv.DictWriter(out, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
    print(json.dumps(report, indent=2))
