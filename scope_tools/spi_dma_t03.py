"""Run T03 on the PWM-inhibited SPI DMA injection image."""
import json
import re
import subprocess
from pathlib import Path

import serial
from f06_closed_loop_retest import Link
from run_sign_diagnostic import command_frame

out = Path("scope_tools/query_logs/spi_dma_bench")
symbol_bytes = (out / "t03_uart_symbols.txt").read_bytes()
symbols = symbol_bytes.decode("utf-16" if symbol_bytes[:2] in (b"\xff\xfe", b"\xfe\xff") else "utf-8-sig")
cli = ["E:/APP/ProgramFile/STM32Cubeprogrammer/bin/STM32_Programmer_CLI.exe",
       "-c", "port=SWD", "sn=0667FF495169695067233021", "mode=HotPlug", "freq=950"]
names = ["g_spiBenchOutcome", "g_spiBenchPublished", "g_encoderFailed", "g_encoderConsumed"]
addresses = [re.search(r"\b" + name + r"\s+(0x[0-9a-f]+)\s+Gb", symbols, re.I)[1]
             for name in names] + ["0x40012C44", "0x48000410"]


def snapshot(filename):
    args = cli + [part for address in addresses for part in ("-r32", address, "4")]
    body = subprocess.check_output(args).decode("ascii", "replace")
    (out / filename).write_text(body, encoding="utf-8")
    values = [int(re.search(r"^" + a + r"\s*:\s*([0-9a-f]{8})", body, re.I | re.M)[1], 16)
              for a in addresses]
    assert not values[-2] & 0x8000 and not values[-1] & 0x400, "PWM or driver enabled"
    return values


results = []
with serial.Serial("COM8", 115200, timeout=.015, write_timeout=.2) as port:
    link = Link(port, out / "t03_com8.bin")
    link.pump(.5)
    v = link.latest()
    assert v[21] == v[55] == 0 and 22 < v[30] < 26
    seq = int(v[27])
    for case, expected in enumerate((0x01000001, 0x00010101, 0x00050101, 0x00010101), 1):
        before = snapshot(f"t03_{case}_before.log")
        seq = (seq + 1) % 256
        first_frame = len(link.frames)
        port.write(command_frame(0x1e, seq, 9100 + case))
        link.pump(.4)
        ack = next(f["values"][28] for f in link.frames[first_frame:] if f["values"][27] == seq)
        after = snapshot(f"t03_{case}_after.log")
        passed = (ack == 0 and after[0] == expected and after[1] > before[1]
                  and after[3] > after[1] and after[2] - before[2] == (case != 1))
        results.append(dict(case=case, ack=ack, outcome=hex(after[0]),
                            failure_delta=after[2] - before[2], publication=after[1],
                            consumed=after[3], passed=passed))
        (out / "t03_results.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
        print(results[-1], flush=True)
        assert passed
    link.close()
