"""Compare the D-step post-step fast trace with its simultaneous encoder-rate trace."""

import argparse
import csv
import json
import struct
from pathlib import Path

from f06_d_step_analysis import analyze

RECORD = struct.Struct("<hh6H")
FLAG_NAMES = ("id_pi_voltage", "iq_pi_voltage", "id_integrator_held",
              "iq_integrator_held", "dq_voltage_scaled_and_integrators_rolled_back",
              "svpwm_voltage_scaled")


def metrics(ids, target, period_ms):
    step = target - 100
    first = next((i for i, value in enumerate(ids) if value >= 100 + .1 * step), None)
    last = next((i for i, value in enumerate(ids) if value >= 100 + .9 * step), None)
    outside = max((i for i, value in enumerate(ids) if abs(value - target) > 20), default=-1)
    peak = max(ids)
    return dict(rise_ms=(last - first) * period_ms if last is not None else None,
                peak_mA=peak, peak_ms=ids.index(peak) * period_ms,
                overshoot_pct=100 * (peak - target) / step,
                settling_ms=(outside + 1) * period_ms if (len(ids) - 1 - outside) * period_ms >= 20 else None)


def compare(folder, *, allow_missing_first=False):
    slow, baseline = analyze(folder, allow_missing_first=allow_missing_first)
    timing = json.loads((folder / "fast_timing.json").read_text(encoding="utf-8-sig"))
    trace = folder / "fast_trace.bin"
    count = timing["count"]
    if not trace.exists():
        if count != 0:
            raise ValueError("Missing fast trace")
        return dict(timing=timing, slow=baseline)
    raw = list(RECORD.iter_unpack(trace.read_bytes()))
    if len(raw) != count or not 980 <= count <= 1000:
        raise ValueError(f"Unexpected number of committed post-step samples: {len(raw)}/{count}")
    columns = ("id_mA", "iq_mA", "adc_a", "adc_b", "adc_c", "flags", "execution_cycles", "margin_ticks")
    zero = timing["zero_counts"]
    adc_mA_per_count = 33000 / 4096
    sample_csv = folder / "fast_trace.csv"
    with sample_csv.open("x", encoding="utf-8", newline="") as out:
        writer = csv.writer(out)
        writer.writerow(("nominal_ms", *columns, "ia_mA", "ib_mA", "ic_mA"))
        for i, row in enumerate(raw):
            writer.writerow((i / 10, *row, *((z - v) * adc_mA_per_count for z, v in zip(zero, row[2:5]))))
    ids = [r[0] for r in raw]
    target = baseline["target_mA"]
    slow_ids = [r["id_mA"] for r in slow if baseline["step_ms"] <= r["ms"]
                and (r["ms"] - baseline["step_ms"]) * 10 < count]
    high_rate = metrics(ids, target, .1)
    low_rate = metrics(slow_ids, target, 1)
    return dict(timing=timing, slow=baseline, fast=high_rate, simultaneous_1khz=low_rate,
                fast_minus_1khz={key: high_rate[key] - low_rate[key] if None not in (high_rate[key], low_rate[key])
                                 else None for key in high_rate},
                decimation_1khz=[metrics(ids[phase::10], target, 1) for phase in range(10)],
                fast_iq_peak_mA=max(abs(r[1]) for r in raw),
                fast_peak_phase_mA=max(abs(z - v) * adc_mA_per_count for r in raw
                                      for z, v in zip(zero, r[2:5])),
                limit_samples={name: sum(bool(r[5] & (1 << bit)) for r in raw)
                               for bit, name in enumerate(FLAG_NAMES)})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    args = parser.parse_args()
    print(json.dumps([compare(folder) for folder in args.folders], indent=2))
