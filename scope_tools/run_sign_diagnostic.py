"""Wait for a live 24 V bus, send UART opcode 0x19, and record the response.

The diagnostic firmware runs a fixed open-loop sequence and stops itself. This
script only sends the request (and a 0x30 stop if the sequence overruns), while
recording every serial byte and decoded JustFloat frame.
"""

from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

import serial

from capture_justfloat import TAIL, decode_frames


def crc8(data: bytes) -> int:
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ (0x07 if crc & 0x80 else 0)) & 0xFF
    return crc


def command_frame(opcode: int, sequence: int, value: int = 0) -> bytes:
    body = bytes([0xA5, opcode & 0xFF, sequence & 0xFF]) + struct.pack("<i", value)
    return body + bytes([crc8(body)])


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--wait-ready", type=float, default=120.0)
    parser.add_argument("--post-seconds", type=float, default=3.0)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--label", default="sign_diag_run")
    args = parser.parse_args()

    assert crc8(bytes.fromhex("A5010100000000")) == 0xCA
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    raw_path = out / f"{args.label}.bin"
    frames_path = out / f"{args.label}.jsonl"
    meta_path = out / f"{args.label}.meta.json"
    events_path = out / f"{args.label}.events.json"

    frames: list[dict] = []
    buffer = bytearray()
    synced = False
    events: dict[str, float | str | int] = {}
    request = command_frame(0x19, 1, 0)
    stop_request = command_frame(0x30, 2, 0)
    events["request_hex"] = request.hex(" ")
    events["stop_request_hex"] = stop_request.hex(" ")

    ser = serial.Serial(
        port=args.port,
        baudrate=args.baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.05,
    )
    ser.reset_input_buffer()
    opened = time.monotonic()
    events["opened_monotonic"] = opened
    total = 0
    sent = False
    stop_sent = False
    ready_since: float | None = None
    last_status_print = 0.0
    try:
        with raw_path.open("wb") as raw_file:
            while True:
                now = time.monotonic()
                if not sent and now - opened > args.wait_ready:
                    print("timeout waiting for 24 V bus; no command sent", flush=True)
                    return 2
                data = ser.read(4096)
                if data:
                    raw_file.write(data)
                    total += len(data)
                    buffer.extend(data)
                    if len(buffer) > 100000:
                        del buffer[:50000]
                    synced = decode_frames(buffer, frames, synced)
                while frames and frames[-1].get("values", [None]) is not None:
                    # Stop condition is evaluated against the latest decoded frame.
                    v = frames[-1]["values"]
                    now = time.monotonic()
                    if not sent:
                        if len(v) == 62 and v[21] == 0.0 and v[31] == 2.0 and \
                                22.0 < v[30] < 26.0 and v[55] == 0.0:
                            if ready_since is None:
                                ready_since = now
                                events["ready_monotonic"] = ready_since
                                print(
                                    f"24 V bus normal: {v[30]:.3f} V; sending {request.hex(' ')}",
                                    flush=True,
                                )
                            if now - ready_since >= 0.25:
                                ser.write(request)
                                ser.flush()
                                events["request_sent_monotonic"] = time.monotonic()
                                sent = True
                                ready_since = None
                        else:
                            ready_since = None
                    elif not stop_sent and now - float(events["request_sent_monotonic"]) > 1.8 and v[21] == 9.0:
                        ser.write(stop_request)
                        ser.flush()
                        events["stop_sent_monotonic"] = time.monotonic()
                        stop_sent = True
                        print("diagnostic still active after 1.8 s; sent 0x30 stop", flush=True)
                    if sent and now - float(events["request_sent_monotonic"]) >= args.post_seconds:
                        events["capture_end_monotonic"] = time.monotonic()
                        print(
                            f"capture complete: {len(frames)} frames, mode={v[21]:.0f}, "
                            f"stopReason={v[32]:.0f}, faultCode={v[55]:.0f}, committed={v[51]:.0f}",
                            flush=True,
                        )
                        break
                    if now - last_status_print >= 2.0 and not sent:
                        last_status_print = now
                        if frames:
                            print(
                                f"waiting: vbus={v[30]:.3f} V state={v[31]:.0f} "
                                f"mode={v[21]:.0f} fault={v[55]:.0f}",
                                flush=True,
                            )
                    break
                else:
                    pass
                if sent and time.monotonic() - float(events["request_sent_monotonic"]) >= args.post_seconds:
                    events["capture_end_monotonic"] = time.monotonic()
                    print("capture complete (no new frame)", flush=True)
                    break
    finally:
        ser.close()

    t0 = frames[0]["t_monotonic"] if frames else opened
    with frames_path.open("w", encoding="utf-8") as fp:
        for frame in frames:
            frame["t_s"] = frame.pop("t_monotonic") - t0
            fp.write(json.dumps(frame, separators=(",", ":")) + "\n")
    meta = {
        "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "port": args.port,
        "baud": args.baud,
        "raw_bytes": total,
        "frames": len(frames),
        "channel_counts": sorted({f["channel_count"] for f in frames}),
        "sent": sent,
        "stop_sent": stop_sent,
        "events": events,
    }
    meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    if sent:
        events["request_sent_t_s"] = float(events["request_sent_monotonic"]) - t0
    events_path.write_text(json.dumps(events, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(meta, ensure_ascii=False, indent=2), flush=True)
    return 0 if sent else 1


if __name__ == "__main__":
    raise SystemExit(main())
