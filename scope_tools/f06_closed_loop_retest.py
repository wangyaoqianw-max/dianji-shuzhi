"""Load F06 PI gains, then test a small Iq pulse and the 50 mA alignment.

F06 gains are RAM-only and were cleared by the flash reset, so they are written
and independently read back first. The script waits for the 24 V bus to be
turned on, runs a 20 mA / 250 ms Iq pulse, checks that feedback tracks with the
correct sign, and only then requests the original 50 mA alignment.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from datetime import datetime
from pathlib import Path

import serial

from capture_justfloat import decode_frames
from run_sign_diagnostic import command_frame


class Link:
    def __init__(self, ser: serial.Serial, raw_path: Path):
        self.ser = ser
        self.raw_file = raw_path.open("wb")
        self.raw_bytes = 0
        self.buffer = bytearray()
        self.synced = False
        self.frames: list[dict] = []

    def pump(self, seconds: float) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            data = self.ser.read(4096)
            if not data:
                continue
            self.raw_file.write(data)
            self.raw_bytes += len(data)
            self.buffer.extend(data)
            if len(self.buffer) > 100000:
                del self.buffer[:50000]
            self.synced = decode_frames(self.buffer, self.frames, self.synced)

    def latest(self) -> list[float] | None:
        return self.frames[-1]["values"] if self.frames else None

    def close(self) -> None:
        self.raw_file.close()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--wait-ready", type=float, default=120.0)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--label", default="f06_closed_loop_retest")
    parser.add_argument("--low-ma", type=int, default=20)
    parser.add_argument("--align-ma", type=int, default=50)
    args = parser.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    raw_path = out / f"{args.label}.bin"
    frames_path = out / f"{args.label}.jsonl"
    meta_path = out / f"{args.label}.meta.json"

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    ser.reset_input_buffer()
    link = Link(ser, raw_path)
    events: list[dict] = []
    gains = [(0x50, 10, 725, 725), (0x51, 11, 1382300, 1382300),
             (0x52, 12, 725, 725), (0x53, 13, 1382300, 1382300)]
    reads = [(0x40, 14, 725), (0x41, 15, 1382300), (0x42, 16, 725), (0x43, 17, 1382300)]

    def response(seq: int, expected_readback: int | None, timeout: float = 1.0) -> float | None:
        deadline = time.monotonic() + timeout
        seen = len(link.frames)
        while time.monotonic() < deadline:
            link.pump(0.05)
            for r in link.frames[seen:]:
                v = r["values"]
                if int(v[27]) == seq:
                    ok = int(v[28]) == 0 and (expected_readback is None or
                                              abs(v[54] - expected_readback) < 0.5)
                    events.append({"kind": "response", "seq": seq, "result": v[28],
                                   "readback": v[54], "t_s": r["t_monotonic"], "ok": ok})
                    print(f"seq {seq}: result={v[28]:.0f} readback={v[54]:.0f} ok={ok}", flush=True)
                    return v[28] if ok else float("inf")
            seen = len(link.frames)
        return None

    try:
        # Establish telemetry.
        while not link.frames:
            link.pump(0.1)
        for opcode, seq, value, readback in gains:
            ser.write(command_frame(opcode, seq, value))
            ser.flush()
            if response(seq, readback) != 0.0:
                print("gain write failed", flush=True)
                return 3
        for opcode, seq, readback in reads:
            ser.write(command_frame(opcode, seq, 0))
            ser.flush()
            if response(seq, readback) != 0.0:
                print("gain readback failed", flush=True)
                return 3
        print("RAM gains loaded and read back; waiting for 24 V bus", flush=True)

        opened_wait = time.monotonic()
        ready_since = None
        while time.monotonic() - opened_wait < args.wait_ready:
            link.pump(0.05)
            v = link.latest()
            if v is None:
                continue
            if v[21] == 0.0 and v[31] == 2.0 and 22.0 < v[30] < 26.0 and v[55] == 0.0:
                if ready_since is None:
                    ready_since = time.monotonic()
                if time.monotonic() - ready_since >= 0.25:
                    break
            else:
                ready_since = None
        else:
            print("timeout waiting for 24 V; no F06 command sent", flush=True)
            return 2
        print(f"24 V normal: {link.latest()[30]:.3f} V; requesting {args.low_ma} mA Iq pulse", flush=True)

        # Stage 1: 20 mA Iq step, self-stops after 250 ms and does not latch.
        t_low_send = 0.0
        low_seq = 0
        for attempt in range(56):
            low_seq = 100 + attempt
            t_low_send = time.monotonic()
            ser.write(command_frame(0x17, low_seq, args.low_ma))
            ser.flush()
            answer = response(low_seq, None, timeout=0.3)
            if answer == 0.0:
                break
            if answer is None or not math.isinf(answer):
                print("low-current command timed out or invalid response", flush=True)
                return 4
            # Sweep the delay across the 25 ms telemetry cadence instead of
            # always landing at the same phase of the main-loop schedule.
            link.pump(0.001 + 0.0015 * (attempt % 16))
        else:
            print("low-current command was rejected in all 56 attempts", flush=True)
            return 4
        start_idx = len(link.frames)
        saw_active = False
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            link.pump(0.02)
            for r in link.frames[start_idx:]:
                v = r["values"]
                if v[21] == 1.0:
                    saw_active = True
                elif saw_active and v[21] == 0.0:
                    break
            if saw_active and link.latest()[21] == 0.0:
                break
        link.pump(0.25)
        v = link.latest()
        active = [r["values"] for r in link.frames[start_idx:] if r["values"][21] == 1.0]
        if not active:
            print("no active frames captured for low-current pulse", flush=True)
            return 5
        ia_mean = sum(x[12] for x in active) / len(active)
        ib_mean = sum(x[13] for x in active) / len(active)
        ic_mean = sum(x[14] for x in active) / len(active)
        id_mean = (2 * ia_mean - ib_mean - ic_mean) / 3.0
        iq_mean = (ib_mean - ic_mean) / math.sqrt(3.0)
        print(
            f"low-current active_frames={len(active)} mean Ia/Ib/Ic="
            f"{ia_mean*1000:+.1f}/{ib_mean*1000:+.1f}/{ic_mean*1000:+.1f} mA "
            f"Id={id_mean*1000:+.1f} mA Iq={iq_mean*1000:+.1f} mA; "
            f"final mode={v[21]:.0f} stop={v[32]:.0f} fault={v[55]:.0f}",
            flush=True,
        )
        low_ok = (v[21] == 0.0 and int(v[55]) == 0 and int(v[32]) == 6 and
                  iq_mean > 0.005 and abs(id_mean) < 0.02)
        events.append({"kind": "low_pulse", "t_send": t_low_send, "n": len(active),
                       "Ia_A": ia_mean, "Ib_A": ib_mean, "Ic_A": ic_mean,
                       "Id_A": id_mean, "Iq_A": iq_mean, "stop": v[32], "fault": v[55],
                       "ok": bool(low_ok)})
        if not low_ok:
            print("low-current pulse did not pass; alignment NOT requested", flush=True)
            return 6

        # Stage 2: original alignment command, 50 mA target, 200 ms ramp.
        print(f"low-current pulse tracked correctly; requesting {args.align_ma} mA alignment", flush=True)
        t_align_send = time.monotonic()
        align_seq = 200
        ser.write(command_frame(0x18, align_seq, args.align_ma))
        ser.flush()
        if response(align_seq, None) != 0.0:
            print("alignment command rejected", flush=True)
            return 7
        start_idx = len(link.frames)
        saw_active = False
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            link.pump(0.02)
            for r in link.frames[start_idx:]:
                v = r["values"]
                if v[21] == 1.0:
                    saw_active = True
                elif saw_active and v[21] == 0.0:
                    break
            if saw_active and link.latest()[21] == 0.0:
                break
        link.pump(1.0)
        v = link.latest()
        active = [r["values"] for r in link.frames[start_idx:] if r["values"][21] == 1.0]
        print(
            f"alignment finished: active_frames={len(active)} final mode={v[21]:.0f} "
            f"stop={v[32]:.0f} fault={v[55]:.0f} committed={v[51]:.0f} "
            f"electricalRefValid={int(v[41]) & 2}",
            flush=True,
        )
        events.append({"kind": "alignment", "t_send": t_align_send, "n": len(active),
                       "stop": v[32], "fault": v[55], "committed": v[51]})
        return 0
    finally:
        ser.close()
        link.close()
        t0 = link.frames[0]["t_monotonic"] if link.frames else time.monotonic()
        with frames_path.open("w", encoding="utf-8") as fp:
            for frame in link.frames:
                frame["t_s"] = frame.pop("t_monotonic") - t0
                fp.write(json.dumps(frame, separators=(",", ":")) + "\n")
        for event in events:
            if "t_s" in event:
                event["t_s"] -= t0
            if "t_send" in event:
                event["t_send"] -= t0
        meta = {
            "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
            "raw_bytes": link.raw_bytes,
            "frames": len(link.frames),
            "channel_counts": sorted({f["channel_count"] for f in link.frames}),
            "events": events,
        }
        meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(meta, ensure_ascii=False, indent=2), flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
