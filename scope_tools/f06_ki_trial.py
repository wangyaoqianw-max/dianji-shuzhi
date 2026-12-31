"""Run one authorized F06 D-axis PI trial and save both SWD traces."""
import json
import os
from pathlib import Path
import re
import subprocess
import sys

from f06_fast_trace_analysis import compare

ROOT = Path(__file__).resolve().parent
CLI = ["E:/APP/ProgramFile/STM32Cubeprogrammer/bin/STM32_Programmer_CLI.exe",
       "-c", "port=SWD", "mode=HOTPLUG", "freq=950"]
STATUS = ["-r32", "0x40012C44", "4", "-r32", "0x48000410", "4",
          "-r32", "0x200001A4", "4", "-r32", "0x20000218", "4",
          "-r32", "0x20000048", "4"]

def read_swd(args, log=None):
    result = subprocess.run(CLI + args, capture_output=True, text=True, errors="replace")
    if log:
        log.write_text(result.stdout + result.stderr, encoding="utf-8")
    result.check_returncode()
    return [int(word, 16) for line in result.stdout.splitlines()
            if (match := re.fullmatch(r"0x[0-9A-Fa-f]+\s*:\s*(.*)", line.strip()))
            for word in match[1].split()]

def disabled(bdtr, gpio):
    return not (bdtr & 0x8000 or gpio & 0x400) and bool(gpio & 0x800)

ki = sys.argv[1]
kp = sys.argv[2] if len(sys.argv) > 2 else "0.0725"
target = sys.argv[3] if len(sys.argv) > 3 else "500"
if ki not in ("138.230", "110.584", "82.938", "55.292"):
    raise ValueError("unexpected Ki")
if kp not in ("0.0725", "0.0580", "0.0435"):
    raise ValueError("unexpected Kp")
if target not in ("500", "750") or (target == "750" and (kp, ki) != ("0.0725", "110.584")):
    raise ValueError("unexpected qualification target or gains")
before = read_swd(STATUS)
if not disabled(*before[:2]):
    raise RuntimeError(f"preflight power state: {before}")
result = subprocess.run([sys.executable, str(ROOT / "f06_rotor_pulse.py"), "D-step",
                         "--fast-trace", "--step-target-ma", target, "--id-kp", kp, "--id-ki", ki,
                         "--iq-kp", "0.0725", "--iq-ki", "138.23"],
                        capture_output=True, text=True, errors="replace",
                        env={**os.environ, "PYTHONDONTWRITEBYTECODE": "1"})
lines = result.stdout.splitlines()
if not lines:
    raise RuntimeError(result.stderr)
folder = Path(lines[0])
print(folder, flush=True)
(folder / "launch.log").write_text(result.stdout + result.stderr, encoding="utf-8")
(folder / "swd_before.json").write_text(json.dumps(before), encoding="utf-8")
after = read_swd(STATUS, folder / "swd_after.log")
result.check_returncode()
if not disabled(*after[:2]) or after[2:4] != before[2:4] or after[4] not in (198, 199):
    raise RuntimeError(f"post-pulse status: {after}, previous: {before}")
count, cycles, margin, commits, zeros_ab, zero_c, late = read_swd(
    ["-r32", "0x20000170", "24", "-r32", "0x20000164", "4"], folder / "fast_swd.log")
if not 980 <= count <= 1000 or late or margin <= 0:
    raise RuntimeError(f"fast trace status: {count}, {late}, {margin}")
for name, address, size in (("trace", "0x20000290", after[4] * 24),
                            ("fast_trace", "0x20003064", count * 16)):
    read_swd(["-u", address, str(size), str(folder / (name + ".bin"))],
             folder / (name + "_upload.log"))
(folder / "swd_metrics.json").write_text(json.dumps(dict(
    samples=after[4], encoder_failed_delta=after[2]-before[2],
    pwm_late_delta=after[3]-before[3])), encoding="utf-8")
(folder / "fast_timing.json").write_text(json.dumps(dict(
    count=count, worst_cycles=cycles, minimum_margin_ticks=margin, commits=commits,
    zero_counts=[zeros_ab & 65535, zeros_ab >> 16, zero_c & 65535])), encoding="utf-8")
metrics = compare(folder, allow_missing_first=True)
metrics.pop("decimation_1khz")
(folder / "comparison.json").write_text(json.dumps(metrics, indent=2), encoding="utf-8")
print(json.dumps(metrics))
