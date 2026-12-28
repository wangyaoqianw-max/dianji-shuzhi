"""Capture raw JustFloat telemetry from the G431 ST-LINK VCP without writing to it.

The firmware sends 62 little-endian float32 channels followed by the JustFloat
tail 00 00 80 7F. The script preserves every byte read from the serial port and
also writes a decoded JSON Lines record per complete frame.
"""

from __future__ import annotations

import argparse
import json
import struct
import time
from datetime import datetime
from pathlib import Path

import serial


TAIL = b"\x00\x00\x80\x7f"
PAYLOAD_BYTES = {55 * 4, 62 * 4}


def decode_frames(buffer: bytearray, frames: list[dict], started_after_tail: bool) -> bool:
    """Consume complete frames from buffer. Return whether sync was established."""
    while True:
        tail_at = buffer.find(TAIL)
        if tail_at < 0:
            return started_after_tail
        if not started_after_tail:
            if tail_at + len(TAIL) == len(buffer):
                return False
            del buffer[: tail_at + len(TAIL)]
            started_after_tail = True
            continue
        payload = bytes(buffer[:tail_at])
        if len(payload) not in PAYLOAD_BYTES:
            # Lost frame boundary: wait for the next tail and resynchronise.
            del buffer[: tail_at + len(TAIL)]
            continue
        values = list(struct.unpack("<" + "f" * (len(payload) // 4), payload))
        if not all(value == value and abs(value) < 1e30 for value in values):
            del buffer[: tail_at + len(TAIL)]
            continue
        frames.append(
            {
                "t_monotonic": time.monotonic(),
                "channel_count": len(values),
                "values": values,
            }
        )
        del buffer[: tail_at + len(TAIL)]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=float, default=5.0)
    parser.add_argument("--out-dir", required=True)
    parser.add_argument("--label", default="capture")
    args = parser.parse_args()

    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    raw_path = out / f"{args.label}.bin"
    frames_path = out / f"{args.label}.jsonl"
    meta_path = out / f"{args.label}.meta.json"

    started = time.monotonic()
    serial_obj = serial.Serial(
        port=args.port,
        baudrate=args.baud,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=0.05,
        xonxoff=False,
        rtscts=False,
        dsrdtr=False,
    )
    serial_obj.reset_input_buffer()
    frames: list[dict] = []
    buffer = bytearray()
    synced = False
    total = 0
    try:
        with raw_path.open("wb") as raw_file:
            while time.monotonic() - started < args.seconds:
                data = serial_obj.read(4096)
                if not data:
                    continue
                raw_file.write(data)
                total += len(data)
                buffer.extend(data)
                if len(buffer) > 100000:
                    del buffer[:50000]
                synced = decode_frames(buffer, frames, synced)
    finally:
        serial_obj.close()

    # Record host time relative to the first complete frame's monotonic stamp.
    t0 = frames[0]["t_monotonic"] if frames else started
    with frames_path.open("w", encoding="utf-8") as fp:
        for frame in frames:
            frame["t_s"] = frame["t_monotonic"] - t0
            del frame["t_monotonic"]
            fp.write(json.dumps(frame, separators=(",", ":")) + "\n")
    meta = {
        "captured_at": datetime.now().astimezone().isoformat(timespec="seconds"),
        "port": args.port,
        "baud": args.baud,
        "seconds_requested": args.seconds,
        "seconds_elapsed": time.monotonic() - started,
        "raw_bytes": total,
        "frames": len(frames),
        "channel_counts": sorted({f["channel_count"] for f in frames}),
        "first_ts": frames[0]["t_s"] if frames else None,
        "last_ts": frames[-1]["t_s"] if frames else None,
        "raw_path": str(raw_path),
        "frames_path": str(frames_path),
    }
    meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(meta, ensure_ascii=False, indent=2))
    return 0 if frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
