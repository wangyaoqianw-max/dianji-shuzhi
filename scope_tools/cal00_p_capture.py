"""Control and export one CAL00-P RAM capture over the G431 ST-LINK VCP."""

from __future__ import annotations

import argparse
import csv
import json
import struct
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

import serial

from f06_closed_loop_retest import Link
from run_sign_diagnostic import command_frame


CAL00P_ROOT = (Path(__file__).resolve().parents[1] / "03_my_demo" / "01_AI_and_plan" /
               "01_第一阶段_空载FOC三环" / "F_空载电流环" / "F06_电角度标定" /
               "CAL00-P_供电休眠与nFAULT诊断_20261228")
OPCODE = 0x20
SAMPLE_BASE = 64
SAMPLE_STRIDE = 5
EVENT_BASE = SAMPLE_BASE + 1000 * SAMPLE_STRIDE
EVENT_STRIDE = 9
EVENT_CAPACITY = 64


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("arm", "transition", "watch", "sleep", "mark", "seal", "export"))
    parser.add_argument("--trial", type=int)
    parser.add_argument("--level", choices=("sleep", "awake"))
    parser.add_argument("--pre-seconds", type=float, default=1.0)
    parser.add_argument("--post-seconds", type=float, default=5.0)
    parser.add_argument("--seal-after", type=float)
    parser.add_argument("--watch-poll-seconds", type=float, default=0.1)
    parser.add_argument("--watch-timeout-seconds", type=float, default=90.0)
    parser.add_argument("--note", help="note for a manual action recorded by mark")
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--out-root", type=Path, default=CAL00P_ROOT / "raw")
    args = parser.parse_args()

    if args.action in ("arm", "transition", "watch") and args.trial is None:
        parser.error("arm and transition require --trial = P number * 10 + repeat, e.g. 11 for P01 repeat 1")
    if args.action in ("sleep", "transition") and args.level is None:
        parser.error("sleep and transition require --level sleep|awake")
    if args.action not in ("arm", "transition", "watch") and args.trial is not None:
        parser.error("--trial is only used with arm, transition, or watch")
    if args.action not in ("sleep", "transition", "watch") and args.level is not None:
        parser.error("--level is only used with sleep, transition, or watch")
    if args.action != "mark" and args.note is not None:
        parser.error("--note is only used with mark")
    if args.seal_after is not None and args.action not in ("sleep", "mark"):
        parser.error("--seal-after is only used with sleep or mark")
    if args.pre_seconds < 0 or args.post_seconds < 0 or (args.seal_after is not None and args.seal_after < 0):
        parser.error("capture durations cannot be negative")
    if args.watch_poll_seconds <= 0 or args.watch_timeout_seconds <= 0:
        parser.error("watch intervals must be positive")

    sequence = 0
    actions: list[dict] = []
    trial_code: int | None = None
    out_folder: Path | None = None
    session_id = f"{int(time.time())}_{uuid.uuid4().hex[:8]}"
    raw_path = args.out_root / f"pending_{session_id}.bin"
    args.out_root.mkdir(parents=True, exist_ok=True)

    with serial.Serial(args.port, args.baud, timeout=0.015, write_timeout=0.2) as port:
        port.reset_input_buffer()
        link = Link(port, raw_path)

        def request(value: int) -> list[float]:
            nonlocal sequence
            latest = link.latest()
            if latest is None or len(latest) != 62:
                raise RuntimeError("fresh 62-channel telemetry is required")
            sequence = (int(latest[27]) + 1) & 0xff
            first = len(link.frames)
            port.write(command_frame(OPCODE, sequence, value))
            port.flush()
            action = {"utc": datetime.now(timezone.utc).isoformat(),
                      "monotonic": time.monotonic(), "opcode": OPCODE,
                      "sequence": sequence, "value": value}
            if args.action == "mark" and args.note is not None:
                action["note"] = args.note
            actions.append(action)
            deadline = time.monotonic() + 0.6
            while time.monotonic() < deadline:
                link.pump(0.015)
                for frame in link.frames[first:]:
                    values = frame["values"]
                    if len(values) == 62 and int(values[27]) == sequence:
                        if int(values[28]) != 0:
                            raise RuntimeError(f"firmware rejected command value {value}: {values[28]}")
                        return values
            raise RuntimeError(f"missing ACK for command value {value}; no automatic retry")

        try:
            link.pump(0.6)
            if args.action == "arm":
                code = args.trial
                if not (11 <= code <= 63 and code // 10 in range(1, 7) and 1 <= code % 10 <= 3):
                    raise RuntimeError("trial code must be 11..63 with repeat digit 1..3")
                trial_code = code
                request(9000 + code)
                link.pump(args.pre_seconds)
                print(f"CAL00-P trial {code} armed; PWM lock remains latched.", flush=True)
            elif args.action == "transition":
                code = args.trial
                if not (11 <= code <= 63 and code // 10 in range(1, 7) and 1 <= code % 10 <= 3):
                    raise RuntimeError("trial code must be 11..63 with repeat digit 1..3")
                v = link.latest()
                if v is None or len(v) != 62 or v[21] != 0.0 or v[31] != 2.0 or not (22.0 < v[30] < 26.0):
                    raise RuntimeError("transition requires idle mode and a stable 22..26 V bus")
                trial_code = code
                request(9000 + code)
                link.pump(args.pre_seconds)
                request(9100 if args.level == "sleep" else 9101)
                link.pump(args.post_seconds)
                request(9103)
                print(f"trial {code}: nSLEEP {args.level}; capture sealed", flush=True)
            elif args.action == "watch":
                code = args.trial
                if not (41 <= code <= 63 and code // 10 in range(4, 7) and 1 <= code % 10 <= 3):
                    raise RuntimeError("watch trial code must be P04..P06 repeat 1..3")
                trial_code = code
                request(9000 + code)
                if args.level == "awake":
                    v = link.latest()
                    if v is None or len(v) != 62 or v[21] != 0.0 or v[31] != 2.0 or not (22.0 < v[30] < 26.0):
                        raise RuntimeError("watch awake requires idle mode and a stable 22..26 V bus")
                    request(9101)
                link.pump(args.pre_seconds)
                initial_event_count = int(round(request(9)[54]))
                sleep_state = "; nSLEEP awake" if args.level == "awake" else ""
                print(f"CAL00-P trial {code} armed{sleep_state}; watching VM ADC events.", flush=True)
                deadline = time.monotonic() + args.watch_timeout_seconds
                while time.monotonic() < deadline:
                    time.sleep(args.watch_poll_seconds)
                    event_count = int(round(request(9)[54]))
                    if event_count > initial_event_count:
                        print(f"VM ADC event observed; recording {args.post_seconds:g}s post-window.", flush=True)
                        link.pump(args.post_seconds)
                        request(9103)
                        print(f"trial {code}: event-triggered capture sealed", flush=True)
                        break
                else:
                    request(9103)
                    print(f"trial {code}: no VM ADC event before timeout; capture sealed", flush=True)
            elif args.action == "sleep":
                trial_code = int(round(request(2)[54]))
                if not (11 <= trial_code <= 63):
                    raise RuntimeError("no active CAL00-P trial")
                request(9100 if args.level == "sleep" else 9101)
                if args.seal_after is not None:
                    link.pump(args.seal_after)
                    request(9103)
                print(f"nSLEEP command accepted: {args.level}", flush=True)
            elif args.action == "mark":
                trial_code = int(round(request(2)[54]))
                if not (11 <= trial_code <= 63):
                    raise RuntimeError("no active CAL00-P trial")
                request(9102)
                if args.seal_after is not None:
                    link.pump(args.seal_after)
                    request(9103)
                print("manual marker recorded", flush=True)
            elif args.action == "seal":
                trial_code = int(round(request(2)[54]))
                if not (11 <= trial_code <= 63):
                    raise RuntimeError("no active CAL00-P trial")
                request(9103)
                print("capture sealed; export before any reset", flush=True)
            else:
                header = [int(round(request(i)[54])) for i in range(32)]
                if header[0] != 0xca00 or header[1] != 2:
                    raise RuntimeError("a sealed CAL00-P capture is required")
                trial_code = header[2]
                sample_count = header[3]
                event_count = header[9]
                if sample_count > 1000 or event_count > EVENT_CAPACITY:
                    raise RuntimeError("device reported counts outside buffer capacity")
                out_folder = args.out_root / f"P{trial_code // 10:02d}_r{trial_code % 10:02d}"
                out_folder.mkdir(parents=True, exist_ok=True)
                if (out_folder / "samples.csv").exists():
                    raise RuntimeError(f"capture already exported: {out_folder}")
                sample_rows = []
                packed_words = [struct.pack("<I", value & 0xffffffff) for value in header]
                for index in range(sample_count):
                    fields = [int(round(request(SAMPLE_BASE + index * SAMPLE_STRIDE + field)[54]))
                              for field in range(SAMPLE_STRIDE)]
                    packed_words.extend(struct.pack("<I", value & 0xffffffff) for value in fields)
                    tick = fields[0] | (fields[1] << 16)
                    bus_ia = fields[3]
                    ib_ic = fields[4]
                    sample_rows.append({"tick_ms": tick, "bus_adc": bus_ia & 0x0fff,
                                        "ia_adc": (bus_ia >> 12) & 0x0fff,
                                        "ib_adc": ib_ic & 0x0fff,
                                        "ic_adc": (ib_ic >> 12) & 0x0fff,
                                        "state_bits": fields[2]})
                event_rows = []
                for index in range(event_count):
                    fields = [int(round(request(EVENT_BASE + index * EVENT_STRIDE + field)[54]))
                              for field in range(EVENT_STRIDE)]
                    packed_words.extend(struct.pack("<I", value & 0xffffffff) for value in fields)
                    event_rows.append({"tick_ms": fields[0] | (fields[1] << 16),
                                       "dwt_cycles": fields[2] | (fields[3] << 16),
                                       "type": fields[4], "value": fields[5],
                                       "gpio_b_idr": fields[6], "tim1_bdtr": fields[7],
                                       "state_bits": fields[8]})
                final_header = [int(round(request(i)[54])) for i in range(32)]
                if final_header[1:4] != header[1:4] or final_header[9] != header[9]:
                    raise RuntimeError("sealed capture changed during export")

                with (out_folder / "samples.csv").open("w", newline="", encoding="utf-8") as stream:
                    writer = csv.DictWriter(stream, fieldnames=list(sample_rows[0]) if sample_rows else
                                            ["tick_ms", "bus_adc", "ia_adc", "ib_adc", "ic_adc", "state_bits"])
                    writer.writeheader()
                    writer.writerows(sample_rows)
                with (out_folder / "events.csv").open("w", newline="", encoding="utf-8") as stream:
                    writer = csv.DictWriter(stream, fieldnames=["tick_ms", "dwt_cycles", "type", "value",
                                                                "gpio_b_idr", "tim1_bdtr", "state_bits"])
                    writer.writeheader()
                    writer.writerows(event_rows)
                (out_folder / "capture.bin").write_bytes(b"".join(packed_words))
                manifest = {"created_utc": datetime.now(timezone.utc).isoformat(),
                            "source": "UART opcode 0x20 readback; capture.bin stores returned 32-bit words",
                            "port": args.port, "baud": args.baud, "trial_code": trial_code,
                            "firmware_identity": "not independently read by this exporter",
                            "board_revision": "not independently verified",
                            "driver_marking": "not independently verified",
                            "mcu_device_id": "not queried by this exporter",
                            "debug_probe": "not queried by this exporter",
                            "header": header, "telemetry_raw": f"session_{session_id}.bin",
                            "power_conditions": "record in host_actions.jsonl and the experiment log"}
                (out_folder / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
                trigger_event = next((event for event in event_rows if event["type"] == 8), None)
                pre_ms = (trigger_event["tick_ms"] - sample_rows[0]["tick_ms"]
                          if trigger_event is not None and sample_rows else 0)
                post_ms = (sample_rows[-1]["tick_ms"] - trigger_event["tick_ms"]
                           if trigger_event is not None and sample_rows else 0)
                window_complete = (trigger_event is not None and pre_ms >= 1000 and post_ms >= 5000 and
                                   header[5] == 0 and header[6] == 0 and header[10] == 0)
                window_text = (f"pre={pre_ms} ms, post={post_ms} ms" if trigger_event is not None
                               else "no VM_DELTA event")
                if header[4] == 0 and header[5] == 0 and header[6] == 0 and header[10] == 0:
                    integrity = "complete full capture"
                elif window_complete:
                    integrity = (f"complete VM-event window (pre={pre_ms} ms, post={post_ms} ms); "
                                 f"{header[4]} samples before the retained window were overwritten")
                else:
                    integrity = "incomplete"
                (out_folder / "summary.md").write_text(
                    f"# P{trial_code // 10:02d} repeat {trial_code % 10}\n\n"
                    f"- Samples: {sample_count}\n- Events: {event_count}\n"
                    f"- Nominal sample interval: {header[15]} ms\n"
                    f"- Poll interval min/max: {header[19]}/{header[8]} ms\n"
                    f"- Missed periods: {header[6]}\n- ADC read errors: {header[5]}\n"
                    f"- Sample overwrites: {header[4]}\n- Event overflow: {header[10]}\n"
                    f"- First VM-event sample coverage: {window_text}\n"
                    f"- Capture integrity: {integrity}\n\n"
                    "Interpret `state_bits` using the CAL00-P diagnostic code note. "
                    "No VM or nFAULT timing is inferred from host command time.\n",
                    encoding="utf-8")
                request(9104)
                print(f"exported {sample_count} samples and {event_count} events to {out_folder}", flush=True)
        finally:
            link.close()
            if trial_code is not None:
                if out_folder is None:
                    out_folder = args.out_root / f"P{trial_code // 10:02d}_r{trial_code % 10:02d}"
                    out_folder.mkdir(parents=True, exist_ok=True)
                (out_folder / f"session_{session_id}.bin").write_bytes(raw_path.read_bytes())
                with (out_folder / "host_actions.jsonl").open("a", encoding="utf-8") as stream:
                    for action in actions:
                        stream.write(json.dumps(action) + "\n")
            raw_path.unlink(missing_ok=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
