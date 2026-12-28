"""Manually trigger one F06 0x18 run while recording and forwarding JustFloat."""

from __future__ import annotations

import argparse
import json
import queue
import socket
import struct
import tempfile
import threading
import time
from contextlib import ExitStack
from pathlib import Path

import serial

from capture_justfloat import TAIL, decode_frames
from run_sign_diagnostic import command_frame


CHANNELS = 62
BASELINE_SECONDS = 1.0
FRESH_SECONDS = 0.25
TELEMETRY_LOSS_SECONDS = 0.5
ACK_SECONDS = 1.0
RESULT_SECONDS = 8.0
POST_SECONDS = 1.0


def ready(values: list[float]) -> bool:
    return (
        values[21] == values[26] == values[32] == values[55] == 0
        and values[16] == values[53] == 1
        and values[31] == 2
        and 22.0 < values[30] < 26.0
        and (values[33] == 2 or values[44] == 1)
    )


def capture(ser, operator, udp, udp_port, out, align_ma, clock=time.monotonic):
    """Run one session. The operator queue supplies one explicit START token."""
    started = clock()
    ready_since = last_frame = sent_at = stopped_at = None
    last_sequence = -1
    ack_warning = False
    telemetry_warning = False
    buffer = bytearray()
    synced = False
    summary = {
        "result": "interrupted",
        "align_ma": align_ma,
        "result_wait_s": RESULT_SECONDS,
        "frames_62": 0,
        "frames_other": 0,
        "udp_errors": 0,
        "raw_bytes": 0,
        "sequence": None,
        "ack": None,
        "stop": None,
    }
    try:
        with (
            (out / "telemetry.bin").open("xb", buffering=0) as raw,
            (out / "telemetry.jsonl").open("x", encoding="utf-8", buffering=1) as decoded,
        ):
            while True:
                data = ser.read(min(ser.in_waiting or 1, 4096))
                now = clock()
                raw.write(data)
                summary["raw_bytes"] += len(data)
                buffer.extend(data)
                frames = []
                synced = decode_frames(buffer, frames, synced)
                if len(buffer) > 4096:
                    del buffer[:-3]
                    synced = False
                for frame in frames:
                    if frame["channel_count"] != CHANNELS:
                        summary["frames_other"] += 1
                        continue
                    values = frame["values"]
                    frame.pop("t_monotonic")
                    frame["t_s"] = now - started
                    decoded.write(json.dumps(frame, separators=(",", ":")) + "\n")
                    summary["frames_62"] += 1
                    try:
                        udp.sendto(struct.pack("<62f", *values) + TAIL, ("127.0.0.1", udp_port))
                    except OSError:
                        if summary["udp_errors"] == 0:
                            print("FluxScope UDP 转发失败。串口遥测仍在保存。", flush=True)
                        summary["udp_errors"] += 1

                    if ready(values):
                        if ready_since is None or last_frame is None or now - last_frame > FRESH_SECONDS:
                            ready_since = now
                    else:
                        ready_since = None
                    last_frame = now
                    last_sequence = int(values[27])

                    if sent_at is None or stopped_at is not None:
                        continue
                    if summary["ack"] is None and last_sequence == summary["sequence"]:
                        summary["ack"] = {"t_s": now - started, "result": int(values[28])}
                        if values[28] != 0:
                            summary["result"] = "command_rejected"
                            stopped_at = now
                            print(f"板端拒绝命令，CH28={int(values[28])}。请关闭 24 V 电源输出。", flush=True)
                    if values[21] == 0 and values[26] == 0 and (values[32] != 0 or values[55] != 0):
                        summary["stop"] = {
                            "t_s": now - started,
                            "code": int(values[32]),
                            "fault": int(values[55]),
                            "electrical_reference_valid": bool(int(values[41]) & 2),
                            "offset_rad": values[40],
                            "duty": values[23:26],
                            "fault_snapshot": values[55:62],
                        }
                        if summary["ack"] is None:
                            summary["result"] = "stop_without_ack"
                        elif summary["ack"]["result"] == 0:
                            success = (
                                values[32] == 8 and values[55] == 0
                                and summary["stop"]["electrical_reference_valid"]
                                and all(duty == 0 for duty in values[23:26])
                            )
                            summary["result"] = "aligned" if success else "alignment_failed"
                        stopped_at = now
                        print(f"已记录停机，CH32={int(values[32])}，CH55={int(values[55])}。"
                              "请关闭 24 V 电源输出。", flush=True)

                if sent_at is None:
                    try:
                        token = operator.get_nowait()
                    except queue.Empty:
                        continue
                    if token != "START":
                        summary["result"] = "cancelled"
                        break
                    if (ready_since is None or now - ready_since < BASELINE_SECONDS
                            or now - last_frame > FRESH_SECONDS):
                        summary["result"] = "precheck_failed"
                        print("触发前未取得至少 1 秒的连续就绪遥测。", flush=True)
                        break
                    sequence = (last_sequence + 1) & 0xFF
                    request = command_frame(0x18, sequence, align_ma)
                    summary.update(sequence=sequence, sent_t_s=now - started, request_hex=request.hex(),
                                   result="write_unconfirmed")
                    sent_at = now
                    if ser.write(request) != len(request):
                        raise OSError("串口请求未完整写入")
                    summary["result"] = "awaiting_result"
                    print(f"已发送 0x18，序号 {sequence}，给定 {align_ma} mA。", flush=True)
                elif stopped_at is not None:
                    if now - stopped_at >= POST_SECONDS:
                        break
                elif now - sent_at >= RESULT_SECONDS:
                    summary["result"] = "result_timeout"
                    print("8 秒内未确认终态，请立即关闭 24 V 电源输出。", flush=True)
                    break
                elif not ack_warning and summary["ack"] is None and now - sent_at >= ACK_SECONDS:
                    print("1 秒内未确认应答，请关闭 24 V 电源输出。仍继续记录。", flush=True)
                    ack_warning = True
                elif not telemetry_warning and now - last_frame >= TELEMETRY_LOSS_SECONDS:
                    print("62 路遥测中断，请立即关闭 24 V 电源输出。仍继续记录。", flush=True)
                    telemetry_warning = True
    except (OSError, KeyboardInterrupt) as error:
        summary["result"] = "interrupted" if isinstance(error, KeyboardInterrupt) else "io_error"
        summary["error"] = str(error)
        if sent_at is not None:
            print("运行中断，请立即关闭 24 V 电源输出。", flush=True)
    finally:
        with (out / "summary.json").open("x", encoding="utf-8") as file:
            json.dump(summary, file, indent=2, ensure_ascii=False)
    return summary


def read_operator(operator, align_ma):
    try:
        token = input(f"确认固件和 PI 回读，观察正常遥测至少 1 秒。输入 START 单次发送 {align_ma} mA：")
    except EOFError:
        token = ""
    operator.put(token.strip())


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--udp-port", type=int, default=18581)
    parser.add_argument("--align-ma", type=int, default=50)
    parser.add_argument("--out-dir", type=Path, required=True)
    args = parser.parse_args()
    if not 1 <= args.udp_port <= 65535:
        parser.error("--udp-port 必须在 1–65535")
    if not 1 <= args.align_ma <= 100:
        parser.error("--align-ma 必须在 1–100 mA")
    args.out_dir.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="f06_0x18_", dir=args.out_dir))
    print(f"记录目录 {out}", flush=True)
    with ExitStack() as stack:
        ser = serial.Serial(baudrate=115200, timeout=0.05, write_timeout=0.25)
        ser.dtr = ser.rts = False
        ser.port = args.port
        ser.open()
        stack.callback(ser.close)
        udp = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
        operator = queue.Queue()
        threading.Thread(target=read_operator, args=(operator, args.align_ma), daemon=True).start()
        summary = capture(ser, operator, udp, args.udp_port, out, args.align_ma)
    print(f"结果 {summary['result']}，保存 {summary['frames_62']} 帧。")
    return 0 if summary["result"] in ("aligned", "cancelled") else 1


if __name__ == "__main__":
    raise SystemExit(main())
