"""Exercise the current loop with the power driver asleep in the T04 image."""
import json
import re
import subprocess
import sys
from pathlib import Path

import serial
from f06_closed_loop_retest import Link
from run_sign_diagnostic import command_frame

out = Path("scope_tools/query_logs/spi_dma_bench")
prefix = "t04_window" if "--window" in sys.argv[1:] else "t04"
data = (out / f"{prefix}_symbols.txt").read_bytes()
symbols = data.decode("utf-16" if data[:2] in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig")
cli = ["E:/APP/ProgramFile/STM32Cubeprogrammer/bin/STM32_Programmer_CLI.exe",
       "-c", "port=SWD", "sn=0667FF495169695067233021", "mode=HotPlug", "freq=950"]
names = ["g_spiBenchPhaseMask", "g_adcFastMaxCycles", "g_pwmMinimumMarginTicks", "g_pwmCommitCount",
         "g_pwmLateCount", "g_encoderStarted", "g_encoderFailed", "g_encoderSpiUncertainCount",
         "g_encoderSpiObservedMaxCycles", "g_encoderMaxConsumeDelay",
         "g_encoderSpiMaxStartCpuCycles", "g_encoderSpiMaxFinishCpuCycles"]
registers = {"bdtr": "0x40012C44", "tim1_cr1": "0x40012C00", "tim2_cr1": "0x40000000", "pb": "0x48000410"}
addresses = {name: re.search(r"\b" + name + r"\s+(0x[0-9a-f]+)\s+Gb", symbols, re.I)[1] for name in names}
addresses.update(registers)


def snapshot(filename):
    args = cli + [part for addr in addresses.values() for part in ("-r32", addr, "4")]
    raw = subprocess.check_output(args).decode("ascii", "replace")
    (out / filename).write_text(raw, encoding="utf-8")
    values = {name: int(re.search(r"^" + addr + r"\s*:\s*([0-9a-f]{8})", raw, re.I | re.M)[1], 16)
              for name, addr in addresses.items()}
    assert not values["pb"] & 0x400, "Power driver enabled"
    return values


before = snapshot(f"{prefix}_start.log")
assert not before["bdtr"] & 0x8000
with serial.Serial("COM8", 115200, timeout=.015, write_timeout=.2) as port:
    link = Link(port, out / f"{prefix}_com8.bin")
    link.pump(.5)
    v = link.latest()
    assert v[21] == v[55] == 0 and 22 < v[30] < 26
    seq = int(v[27])

    def request(opcode, value):
        global seq
        seq = (seq + 1) % 256
        first = len(link.frames)
        port.write(command_frame(opcode, seq, value))
        link.pump(.11)
        frame = next(f["values"] for f in link.frames[first:] if f["values"][27] == seq)
        assert frame[28] == 0, (opcode, value, frame[28])
        return int(frame[54])

    for i, gain in enumerate((725, 1382300, 725, 1382300)):
        assert request(0x50 + i, gain) == gain and request(0x40 + i, 0) == gain
    try:
        request(0x11, 0)
        link.pump(2.3)
    finally:
        request(0x30, 0)
        link.close()
after = snapshot(f"{prefix}_end.log")
capture = re.search(r"\bg_encoderSpiFirstFailure\s+(0x[0-9a-f]+)\s+Gb", symbols, re.I)[1]
subprocess.check_output(cli + ["-u", capture, "0x464", str(out / f"{prefix}_diagnostics.bin")])
assert not after["bdtr"] & 0x8000 and not after["tim1_cr1"] & 1 and not after["tim2_cr1"] & 1
report = {"start": before, "end": after,
          "faults": after["g_encoderFailed"] - before["g_encoderFailed"],
          "uncertain": after["g_encoderSpiUncertainCount"] - before["g_encoderSpiUncertainCount"],
          "phase_bins": [i for i in range(10) if after["g_spiBenchPhaseMask"] & (1 << i)]}
(out / f"{prefix}_results.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
print(json.dumps(report, indent=2))
