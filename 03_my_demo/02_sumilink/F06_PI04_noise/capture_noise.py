"""Capture each existing F06 noise diagnostic under the frozen candidate PI."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[2]
SCOPE = ROOT / "scope_tools"
CLI = ["E:/APP/ProgramFile/STM32Cubeprogrammer/bin/STM32_Programmer_CLI.exe",
       "-c", "port=SWD", "mode=HOTPLUG", "freq=950"]
STATUS = ["-r32", "0x40012C44", "4", "-r32", "0x48000410", "4",
          "-r32", "0x200001A4", "4", "-r32", "0x20000218", "4",
          "-r32", "0x20000048", "4"]

def swd(args, log):
    proc = subprocess.run(CLI + args, capture_output=True, text=True, errors="replace")
    log.write_text(proc.stdout + proc.stderr, encoding="utf-8")
    proc.check_returncode()
    return [int(word,16) for line in proc.stdout.splitlines()
            if (match := re.fullmatch(r"0x[0-9A-Fa-f]+\s*:\s*(.*)", line.strip()))
            for word in match[1].split()]

def disabled(status):
    bdtr, gpio = status[:2]
    return not (bdtr & 0x8000 or gpio & 0x400) and bool(gpio & 0x800)

test = sys.argv[1]
if test not in ("noise-A", "noise-B", "noise-C", "D-step"):
    raise ValueError(test)
for trial in range(1,4):
    time.sleep(10)
    before = swd(STATUS, OUT / f"{test}_{trial}_preflight.log")
    if not disabled(before):
        raise RuntimeError(f"preflight power state: {before}")
    if test == "D-step":
        cmd = ["f06_ki_trial.py", "110.584", "0.0725", "500"]
    else:
        cmd = ["f06_rotor_pulse.py", test, "--id-kp","0.0725","--id-ki","110.584",
               "--iq-kp","0.0725","--iq-ki","138.230"]
    proc = subprocess.run([sys.executable, str(SCOPE / cmd[0]), *cmd[1:]],
                          capture_output=True, text=True, errors="replace",
                          env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"})
    (OUT / f"{test}_{trial}_capture.log").write_text(proc.stdout+proc.stderr,encoding="utf-8")
    lines = proc.stdout.splitlines()
    if not lines:
        proc.check_returncode()
        raise RuntimeError("missing capture path")
    folder = Path(lines[0])
    print(test, trial, folder, flush=True)
    after = swd(STATUS, folder / f"pi04_{test}_after.log")
    proc.check_returncode()
    run = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
    travel = max((abs(r["travel_count"]) for r in run["active"]), default=0)
    if (not disabled(after) or after[2:4] != before[2:4] or run["stop"] != 6
            or run["fault"] or abs(run["final_travel_count"]) > 2 or travel > 2):
        raise RuntimeError(f"trial requires safety review: {before}, {after}, {run['stop']}, {travel}")
    if test == "D-step":
        m = json.loads((folder / "comparison.json").read_text(encoding="utf-8"))
        if (m["slow"]["peak_travel_count"] > 2 or m["fast_peak_phase_mA"] > 800
                or m["timing"]["minimum_margin_ticks"] < 350 or sum(m["limit_samples"].values())):
            raise RuntimeError("D-step fast trace requires safety review")
    else:
        if after[4] not in (198,199):
            raise RuntimeError(f"unexpected sample count: {after[4]}")
        swd(["-u","0x20000290",str(after[4]*26),str(folder / "trace.bin")],
            folder / "swd_trace.log")
        import struct
        rows = list(struct.iter_unpack("<H3H5h4H", (folder/"trace.bin").read_bytes()))
        expected_flags = 12 if test == "noise-A" else 15
        if (len(rows) != after[4]
                or [r[0] for r in rows] != list(range(200-after[4],200))
                or any(r[-1] != expected_flags for r in rows)):
            raise RuntimeError("noise cache cadence or output flags disagree with trial")
        peak = max(abs(x) for row in rows for x in row[4:7])
        if peak > 800:
            raise RuntimeError(f"unexpected sampled phase peak: {peak} mA")
        (folder / "swd_metrics.json").write_text(json.dumps(dict(
            samples=len(rows), encoder_failed_delta=0,pwm_late_delta=0,
            peak_sampled_phase_mA=peak, output_flags=expected_flags)),encoding="utf-8")
    with (OUT / "bench_runs.tsv").open("a",encoding="utf-8") as log:
        print(test,trial,folder,sep="\t",file=log)
