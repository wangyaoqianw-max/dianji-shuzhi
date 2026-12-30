import json
import time
from pathlib import Path

import serial
from f06_closed_loop_retest import Link
from run_sign_diagnostic import command_frame

out = Path('scope_tools/query_logs/f06_boundary_bench')
with serial.Serial('COM8', 115200, timeout=0.015, write_timeout=0.2) as port:
    link = Link(port, out / 'gain_query.bin')
    link.pump(1.0)
    if not link.frames or link.latest()[21] != 0 or link.latest()[55] != 0:
        raise RuntimeError('idle fault-free telemetry required')
    seq = int(link.latest()[27])
    values = []
    for opcode in range(0x40, 0x44):
        seq = (seq + 1) % 256
        start = len(link.frames)
        port.write(command_frame(opcode, seq, 0))
        deadline = time.monotonic() + 1
        while time.monotonic() < deadline:
            link.pump(0.025)
            match = next((f['values'] for f in link.frames[start:] if f['values'][27] == seq), None)
            if match is not None:
                if match[28] != 0:
                    raise RuntimeError('gain query rejected')
                values.append(int(match[54]))
                break
        else:
            raise RuntimeError('gain query timeout')
    link.close()
    (out / 'gains.json').write_text(json.dumps(values), encoding='utf-8')
    print('read gains', values)
