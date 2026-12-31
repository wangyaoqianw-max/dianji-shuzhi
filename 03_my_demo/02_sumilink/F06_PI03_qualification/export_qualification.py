"""Recompute PI03 and historical D02 metrics from raw caches."""
import csv
import json
from pathlib import Path
from statistics import mean, pstdev
import sys

from PIL import Image, ImageDraw, ImageFont

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
sys.path.insert(0, str(ROOT / "scope_tools"))
from f06_d_step_analysis import analyze
from f06_fast_trace_analysis import FLAG_NAMES, RECORD, metrics

logs = ROOT / "scope_tools/query_logs"
historical = ["rotor_D-step_0xt6xg8_", "rotor_D-step_068vu5vy",
              "rotor_D-step_bjkyq9cx", "rotor_D-step_4dqsbksp"]
current = [Path(line) for line in (OUT / "bench_runs.txt").read_text(
    encoding="utf-8-sig").splitlines() if line and (Path(line) / "comparison.json").is_file()]
records = []
traces = []
for folder in [*(logs / name for name in historical), *current]:
    slow_rows, slow = analyze(folder, allow_missing_first=True)
    t = json.loads((folder / "fast_timing.json").read_text(encoding="utf-8-sig"))
    raw = list(RECORD.iter_unpack((folder / "fast_trace.bin").read_bytes()))
    assert len(raw) == t["count"]
    ids = [r[0] for r in raw]
    target = slow["target_mA"]
    fast = metrics(ids, target, 0.1)
    blocks = [mean(ids[i:i+50]) for i in range(0, len(ids)-49, 50)]
    last_outside = max((i for i,v in enumerate(blocks) if abs(v-target)>20), default=-1)
    phases = [max(abs(zero-row[col])*33000/4096 for row in raw)
              for col,zero in enumerate(t["zero_counts"], start=2)]
    group = "baseline_750" if folder.name in historical else f"candidate_{target}"
    traces.append((group, ids))
    records.append(dict(
        group=group, capture=folder.name, target_mA=target,
        id_kp=slow["applied_pi_fixed"]["id_kp"]/10000,
        id_ki=slow["applied_pi_fixed"]["id_ki"]/10000,
        initial_count=slow["initial_encoder_count"], initial_bus_V=slow["initial_bus_V"],
        sample_count_10k=len(ids), sample_count_1k=len(slow_rows),
        rise_10k_ms=fast["rise_ms"], id_peak_10k_mA=fast["peak_mA"],
        id_peak_time_10k_ms=fast["peak_ms"], overshoot_10k_pct=fast["overshoot_pct"],
        raw_settle_10k_ms=fast["settling_ms"],
        trend_settle_10k_ms=(last_outside+1)*5 if len(blocks)-last_outside-1 >= 4 else None,
        raw_settle_1k_ms=slow["settling_raw_ms"], trend_settle_1k_ms=slow["settling_block_mean_ms"],
        tail_mean_1k_mA=slow["tail_mean_mA"], tail_error_1k_mA=slow["tail_error_mA"],
        tail_std_1k_mA=slow["tail_std_mA"], tail_pp_1k_mA=slow["tail_pp_mA"],
        tail_error_10k_mA=mean(ids[-250:])-target, tail_std_10k_mA=pstdev(ids[-250:]),
        tail_pp_10k_mA=max(ids[-250:])-min(ids[-250:]),
        iq_peak_10k_mA=max(abs(row[1]) for row in raw),
        ia_peak_mA=phases[0], ib_peak_mA=phases[1], ic_peak_mA=phases[2],
        phase_protection_margin_mA=900-max(phases),
        peak_dq_voltage_utilization_pct=100*slow["peak_dq_voltage_utilization"],
        **{name:sum(bool(row[5] & (1<<bit)) for row in raw) for bit,name in enumerate(FLAG_NAMES)},
        max_execution_us=t["worst_cycles"]/170, min_pwm_tick=t["minimum_margin_ticks"],
        min_pwm_us=t["minimum_margin_ticks"]/170, stop=slow["stop"], fault=slow["fault"],
        encoder_failed=slow["encoder_failed_delta"], pwm_late=slow["pwm_late_delta"],
        peak_travel_count=slow["peak_travel_count"], final_travel_count=slow["final_travel_count"]))
with (OUT / "trial_metrics.csv").open("w", newline="", encoding="utf-8") as stream:
    writer = csv.DictWriter(stream, fieldnames=list(records[0]))
    writer.writeheader()
    writer.writerows(records)

colors = {"baseline_750":"#aaa3b3", "candidate_500":"#ca512b", "candidate_750":"#0061a5"}
img = Image.new("RGB", (1160, 550), "white")
draw = ImageDraw.Draw(img)
label = ImageFont.truetype("arial.ttf", 17)
title = ImageFont.truetype("arial.ttf", 25)
draw.text((62, 18), "D-axis qualification | Step-aligned raw Id at 10 kHz", font=title, fill="#202832")
for panel, xmax in enumerate((20, 100)):
    x0, y0, w, h = 62+570*panel, 452, 480, 350
    def point(t, v):
        return x0 + t*w/xmax, y0 - v*h/900
    for ma in range(100, 901, 100):
        x, y = point(0, ma)
        draw.line((x,y,x+w,y), fill="#aab0b7" if ma==500 else "#e6e8eb")
        draw.text((x-37,y-8),str(ma),font=label,fill="#333333")
    x,y=point(0,750)
    draw.line((x,y,x+w,y),fill="#aab0b7")
    grid = 5 if panel == 0 else 20
    for ms in range(0,xmax+1,grid):
        x,y=point(ms,0)
        draw.line((x,y,x,y-h),fill="#e6e8eb")
        draw.text((x-5,y+4),str(ms),font=label,fill="#333333")
    for group, ids in traces:
        draw.line([point(i/10,v) for i,v in enumerate(ids[:xmax*10+1])], fill=colors[group])
    draw.text((x0,y0-h-26),"Id (mA)",font=label,fill="#333333")
    draw.text((x0+145,y0+33),"Time after step (ms)",font=label,fill="#333333")
for i, (group, color) in enumerate(colors.items()):
    if any(g == group for g,_ in traces):
        x=62+i*270
        draw.line((x,522,x+24,522),fill=color,width=3)
        draw.text((x+32,511), group.replace("_"," ")+" mA", font=label, fill="#333333")
img.save(OUT / "bench_compare.png")
