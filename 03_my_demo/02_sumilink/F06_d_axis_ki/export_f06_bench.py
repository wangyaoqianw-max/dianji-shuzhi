"""Export F06 trial metrics and plots from the retained raw captures."""
import csv
import json
from pathlib import Path
from statistics import mean, pstdev
import sys

from PIL import Image, ImageDraw, ImageFont

out = Path(__file__).resolve().parent
tune_kp = sys.argv[1] == "--kp"
if tune_kp:
    out = out.parent / "F06_d_axis_kp"
captures = [Path(arg) for arg in sys.argv[2 if tune_kp else 1:]]
records = []
traces = {}
for folder in captures:
    m = json.loads((folder / "comparison.json").read_text(encoding="utf-8"))
    swd = json.loads((folder / "swd_metrics.json").read_text(encoding="utf-8-sig"))
    s, f, t = (m[key] for key in ("slow", "fast", "timing"))
    with (folder / "fast_trace.csv").open(newline="", encoding="utf-8") as stream:
        raw = list(csv.DictReader(stream))
    ids = [int(row["id_mA"]) for row in raw]
    times = [float(row["nominal_ms"]) for row in raw]
    blocks = [mean(ids[i:i+50]) for i in range(0, len(ids)-49, 50)]
    outside = max((i for i, v in enumerate(blocks) if abs(v-500) > 20), default=-1)
    ki = s["applied_pi_fixed"]["id_ki"] / 10000
    kp = s["applied_pi_fixed"]["id_kp"] / 10000
    traces.setdefault(kp if tune_kp else ki, []).append(list(zip(times, ids)))
    records.append(dict(
        capture=folder.name, ki=ki, kp=kp, initial_count=s["initial_encoder_count"],
        initial_bus_V=s["initial_bus_V"], rise_10k_ms=f["rise_ms"], overshoot_10k_pct=f["overshoot_pct"],
        raw_settle_10k_ms=f["settling_ms"],
        trend_settle_10k_ms=(outside+1)*5 if len(blocks)-outside-1 >= 4 else None,
        tail_error_10k_mA=mean(ids[-250:])-500, tail_std_10k_mA=pstdev(ids[-250:]),
        iq_peak_10k_mA=m["fast_iq_peak_mA"],
        **{f"{phase}_peak_10k_mA": max(abs(float(row[phase+"_mA"])) for row in raw)
           for phase in ("ia", "ib", "ic")},
        **m["limit_samples"], max_execution_us=t["worst_cycles"]/170,
        min_pwm_margin_tick=t["minimum_margin_ticks"],
        min_pwm_margin_us=t["minimum_margin_ticks"]/170,
        samples_1k=swd["samples"], rise_1k_ms=s["rise_ms"], overshoot_1k_pct=s["overshoot_pct"],
        raw_settle_1k_ms=s["settling_raw_ms"], trend_settle_1k_ms=s["settling_block_mean_ms"],
        tail_mean_1k_mA=s["tail_mean_mA"], tail_error_1k_mA=s["tail_error_mA"],
        tail_std_1k_mA=s["tail_std_mA"],
        stop=s["stop"], fault=s["fault"], pwm_late=s["pwm_late_delta"],
        encoder_failed=s["encoder_failed_delta"], peak_travel_count=s["peak_travel_count"]))
with (out / "bench_metrics.csv").open("w", newline="", encoding="utf-8") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(records[0]))
    writer.writeheader()
    writer.writerows(records)

img = Image.new("RGB", (1120, 555), "white")
draw = ImageDraw.Draw(img)
font = ImageFont.truetype("arial.ttf", 17)
title = ImageFont.truetype("arial.ttf", 25)
draw.text((62, 18), "D-axis current step | Raw 10 kHz, all repeats", font=title, fill="#1c2530")
colors = ("#005eac", "#bd481f", "#278057", "#7c4099")
for panel, limit in enumerate((22, 100)):
    x0 = 65 + panel*550
    y0 = 460
    w, h = 450, 365
    def point(t, current):
        return x0 + t*w/limit, y0 - (current-60)*h/580
    for value in (100, 200, 300, 400, 500, 600):
        px, py = point(0, value)
        draw.line((px, py, px+w, py), fill="#a9adb4" if value == 500 else "#e4e7ec")
        draw.text((px-38, py-9), str(value), font=font, fill="#333333")
    for t in (range(0, 23, 5) if panel == 0 else range(0, 101, 20)):
        px, py = point(t, 60)
        draw.line((px, py, px, py-h), fill="#e4e7ec")
        draw.text((px-5, py+5), str(t), font=font, fill="#333333")
    draw.text((x0+130, y0+34), "Time after step (ms)", font=font, fill="#333333")
    draw.text((x0, y0-h-28), "Id (mA)", font=font, fill="#333333")
    for (ki, group), color in zip(traces.items(), colors):
        for trace in group:
            draw.line([point(t, y) for t, y in trace if t <= limit], fill=color, width=1)
for i, (gain, color) in enumerate(zip(traces, colors)):
    x = 65+i*180
    draw.line((x, 530, x+23, 530), fill=color, width=3)
    label = f"Kp {gain:.4f}" if tune_kp else f"Ki {gain:.3f}"
    draw.text((x+30, 519), label, font=font, fill="#333333")
img.save(out / "bench_compare.png")
