import json
import time
from pathlib import Path

import serial
from f06_closed_loop_retest import Link
from run_sign_diagnostic import command_frame

out = Path('scope_tools/query_logs/f06_boundary_bench')
gains = json.loads((out / 'gains.json').read_text(encoding='utf-8'))
with serial.Serial('COM8', 115200, timeout=0.015, write_timeout=0.2) as port:
    link = Link(port, out / 'gain_restore.bin')
    link.pump(1.0)
    v = link.latest()
    if v is None or v[21] != 0 or v[55] != 0 or v[31] != 2 or not 22 < v[30] < 26:
        raise RuntimeError('idle fault-free bus required')
    seq = int(v[27])
    for opcode, value in [(0x50 + i, gain) for i, gain in enumerate(gains)] + [
            (0x40 + i, 0) for i in range(4)]:
        seq = (seq + 1) % 256
        start = len(link.frames)
        port.write(command_frame(opcode, seq, value))
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            link.pump(0.025)
            match = next((f['values'] for f in link.frames[start:] if f['values'][27] == seq), None)
            if match is not None:
                expected = gains[opcode - (0x50 if opcode >= 0x50 else 0x40)]
                if match[28] != 0 or int(match[54]) != expected:
                    raise RuntimeError('gain restore or readback failed')
                break
        else:
            raise RuntimeError('gain restore timeout')
    link.close()
    print('restored and independently read gains', gains)
