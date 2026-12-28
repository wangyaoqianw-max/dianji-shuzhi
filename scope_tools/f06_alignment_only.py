"""Run the firmware's original 0x18 fixed-angle alignment and record it."""

from __future__ import annotations

import argparse
import json
import time
from datetime import datetime
from pathlib import Path

import serial

from f06_closed_loop_retest import Link
from run_sign_diagnostic import command_frame


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--wait-ready", type=float, default=120.0)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--label", default="f06_alignment_after_signfix")
    parser.add_argument("--align-ma", type=int, default=50)
    parser.add_argument("--load-gains", action="store_true")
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
    expected_gains = [(725, 0), (1382300, 1), (725, 2), (1382300, 3)]
    try:
        while not link.frames:
            link.pump(0.1)
        if args.load_gains:
            for seq, (value, index) in enumerate(expected_gains, start=10):
                ser.write(command_frame(0x50 + index, seq, value))
                ser.flush()
                deadline = time.monotonic() + 0.8
                found = False
                while time.monotonic() < deadline and not found:
                    link.pump(0.02)
                    for r in link.frames[::-1]:
                        v = r["values"]
                        if int(v[27]) == seq:
                            found = True
                            assert int(v[28]) == 0 and abs(v[54] - value) < 0.5
                            print(f"gain[{index}] write readback={v[54]:.0f}", flush=True)
                            break
                if not found:
                    print(f"no gain-write response for index {index}", flush=True)
                    return 3
        # Read back the four RAM gains that the preceding script loaded.
        for seq, (expected, index) in enumerate(expected_gains, start=30):
            ser.write(command_frame(0x40 + index, seq, 0))
            ser.flush()
            deadline = time.monotonic() + 0.5
            found = False
            while time.monotonic() < deadline and not found:
                link.pump(0.03)
                for r in link.frames[::-1]:
                    v = r["values"]
                    if int(v[27]) == seq:
                        found = True
                        assert int(v[28]) == 0 and abs(v[54] - expected) < 0.5
                        print(f"gain[{index}] readback={v[54]:.0f}", flush=True)
                        break
            if not found:
                print(f"no gain readback for index {index}", flush=True)
                return 3
        print("gains read back; waiting for 24 V bus", flush=True)
        opened = time.monotonic()
        ready_since = None
        while time.monotonic() - opened < args.wait_ready:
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
            print("timeout waiting for 24 V", flush=True)
            return 2
        print(f"24 V normal: {link.latest()[30]:.3f} V; sending 0x18 {args.align_ma} mA", flush=True)
        t_send = time.monotonic()
        ser.write(command_frame(0x18, 200, args.align_ma))
        ser.flush()
        seen = len(link.frames)
        response = None
        deadline = time.monotonic() + 0.8
        while time.monotonic() < deadline and response is None:
            link.pump(0.02)
            for r in link.frames[seen:]:
                v = r["values"]
                if int(v[27]) == 200:
                    response = v
                    break
            seen = len(link.frames)
        if response is None:
            print("no response to alignment command", flush=True)
            return 4
        print(f"alignment response result={response[28]:.0f}", flush=True)
        if int(response[28]) != 0:
            return 4
        start_idx = len(link.frames)
        saw_active = False
        deadline = time.monotonic() + 5.0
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
            f"finished: active_frames={len(active)} mode={v[21]:.0f} stop={v[32]:.0f} "
            f"fault={v[55]:.0f} committed={v[51]:.0f} "
            f"electricalRefValid={(int(v[41]) & 2) // 2} offsetRad={v[40]:.6f}",
            flush=True,
        )
        events.append({"kind": "alignment", "t_send_abs": t_send})
    finally:
        ser.close()
        link.close()
        t0 = link.frames[0]["t_monotonic"] if link.frames else time.monotonic()
        with frames_path.open("w", encoding="utf-8") as fp:
            for frame in link.frames:
                frame["t_s"] = frame.pop("t_monotonic") - t0
                fp.write(json.dumps(frame, separators=(",", ":")) + "\n")
        meta = {
            "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
            "raw_bytes": link.raw_bytes,
            "frames": len(link.frames),
            "channel_counts": sorted({f["channel_count"] for f in link.frames}),
            "t_send": t_send - t0 if "t_send" in locals() else None,
        }
        meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(meta, ensure_ascii=False, indent=2), flush=True)


if __name__ == "__main__":
    raise SystemExit(main())
