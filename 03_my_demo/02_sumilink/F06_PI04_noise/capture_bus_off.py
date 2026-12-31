"""Passively capture three bus-off records without sending UART commands."""
import csv
import math
from pathlib import Path
import sys
import time

import serial

OUT = Path(__file__).resolve().parent
sys.path.insert(0, str(OUT.parents[2] / "scope_tools"))
from f06_closed_loop_retest import Link

for trial in range(1, 4):
    with serial.Serial("COM8", 115200, timeout=0.02) as port:
        link = Link(port, OUT / f"N01_{trial}.bin")
        try:
            link.pump(6.0)
        finally:
            link.close()
    frames = link.frames
    if len(frames) < 160 or any(
            len(f["values"]) != 62 or f["values"][21] or f["values"][55]
            or f["values"][30] > 5.0 or int(f["values"][31]) != 1
            for f in frames):
        raise RuntimeError("output-off, undervoltage and disabled UART capture required")
    with (OUT / f"N01_{trial}.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("host_s", "adc_a", "adc_b", "adc_c", "ia_mA","ib_mA","ic_mA",
                         "id_mA","iq_mA","angle_rad","bus_V","encoder_count"))
        for f in frames:
            v = f["values"]
            ia,ib,ic = v[12:15]
            a = (2*ia-ib-ic)/3
            b = (ib-ic)/math.sqrt(3)
            s,c = math.sin(v[43]),math.cos(v[43])
            writer.writerow((f["t_monotonic"]-frames[0]["t_monotonic"], *v[:3],
                             ia*1000,ib*1000,ic*1000,(a*c+b*s)*1000,(b*c-a*s)*1000,
                             v[43],v[30],int(v[15])))
    print(f"N01 {trial}: {len(frames)} frames, bus {min(f['values'][30] for f in frames):.3f}–"
          f"{max(f['values'][30] for f in frames):.3f} V", flush=True)
    if trial < 3:
        time.sleep(10)
