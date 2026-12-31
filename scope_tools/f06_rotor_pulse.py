"""Run one F06 rotor-frame pulse and retain its telemetry."""

import argparse
from decimal import Decimal, InvalidOperation
import json
import math
import tempfile
import time
from pathlib import Path

import serial

from f06_closed_loop_retest import Link
from run_sign_diagnostic import command_frame

GAIN_NAMES = ("id_kp", "id_ki", "iq_kp", "iq_ki")
BASELINE = (725, 1382300, 725, 1382300)


def fixed_gain(value, maximum):
    try:
        scaled = Decimal(value) * 10000
        if scaled.is_finite() and 0 <= scaled <= maximum and scaled == scaled.to_integral_value():
            return int(scaled)
    except InvalidOperation:
        pass
    raise argparse.ArgumentTypeError(f"expected 0 to {maximum / 10000:g} in increments of 0.0001")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("test", choices=("A", "B", "C", "Q+", "Q-", "D-step", "noise-A", "noise-B", "noise-C"))
    parser.add_argument("--baseline", action="store_true", help="explicitly load the four baseline gains")
    parser.add_argument("--fast-trace", action="store_true", help="enable 10 kHz capture on the diagnostic image")
    parser.add_argument("--gains-only", action="store_true", help="read back gains without starting the motor")
    parser.add_argument("--step-target-ma", type=int, choices=(500, 750), default=500)
    for name, maximum in zip(GAIN_NAMES, BASELINE):
        parser.add_argument("--" + name.replace("_", "-"),
                            type=lambda value, maximum=maximum: fixed_gain(value, maximum))
    args = parser.parse_args()
    overrides = tuple(getattr(args, name) for name in GAIN_NAMES)
    if args.test not in ("D-step", "noise-A", "noise-B", "noise-C") and (
            args.baseline or any(value is not None for value in overrides)):
        parser.error("gain options require D-step or a noise diagnostic")
    if (args.fast_trace or args.step_target_ma != 500) and args.test != "D-step":
        parser.error("fast trace and step target require D-step")
    if args.step_target_ma == 750 and not args.fast_trace:
        parser.error("750 mA requires the fast trace diagnostic image")
    if args.baseline and any(value is not None for value in overrides):
        parser.error("--baseline and individual gain overrides are mutually exclusive")
    iq_ma = {"A": 0, "B": 500, "C": -500, "Q+": 250, "Q-": -250, "D-step": 1, "noise-A": 2, "noise-B": 3, "noise-C": 4}[args.test]
    if args.fast_trace:
        iq_ma = 6 if args.step_target_ma == 750 else 5
    folder = Path(tempfile.mkdtemp(prefix=f"rotor_{args.test}_",
                                  dir=Path(__file__).parent / "query_logs"))
    print(folder, flush=True)
    with serial.Serial("COM8", 115200, timeout=0.015, write_timeout=0.2) as port:
        link = Link(port, folder / "com8.bin")
        pending = False
        seq = 0

        def request(op, value, echo=True):
            nonlocal seq
            seq = (seq + 1) % 256
            seen = len(link.frames)
            port.write(command_frame(op, seq, value))
            for _ in range(20):
                link.pump(0.035)
                for frame in link.frames[seen:]:
                    v = frame["values"]
                    if int(v[27]) == seq:
                        if v[28] != 0 or (echo and v[54] != value):
                            raise RuntimeError(f"0x{op:02x} rejected or readback mismatch: {v[28]}, {v[54]}")
                        return v
                seen = len(link.frames)
            raise RuntimeError(f"0x{op:02x} response timeout")

        try:
            link.pump(0.8)
            v = link.latest()
            if v is None or len(v) != 62 or v[21] or v[55] or v[31] != 2 or not 22 < v[30] < 26:
                raise RuntimeError("idle and normal bus required")
            seq = int(v[27])
            before = tuple(int(request(0x40 + i, 0, echo=False)[54]) for i in range(4))
            requested = BASELINE if args.baseline or (args.test != "D-step" and all(
                value is None for value in overrides)) else tuple(
                old if override is None else override for old, override in zip(before, overrides))
            for i, (old, gain) in enumerate(zip(before, requested)):
                if old != gain:
                    request(0x50 + i, gain)
            applied = tuple(int(request(0x40 + i, 0, echo=False)[54]) for i in range(4))
            if applied != requested:
                raise RuntimeError("gain readback mismatch")
            metadata = {"prior_pi_fixed": dict(zip(GAIN_NAMES, before)),
                        "requested_pi_fixed": dict(zip(GAIN_NAMES, requested)),
                        "applied_pi_fixed": dict(zip(GAIN_NAMES, applied)),
                        "pi_scale": 10000}
            (folder / "pi_readback.json").write_text(json.dumps(metadata, indent=2), encoding="utf-8")
            if args.gains_only:
                v = link.latest()
                status = dict(mode=v[21], fault=v[55], bus_V=v[30], bus_state=v[31],
                              stop=v[32], current_calibration=v[33], encoder_direction=v[38],
                              offset_rad=v[40], reference_state=v[41], flash_offset_state=v[44],
                              encoder_valid=v[16], encoder_count=int(v[15]))
                (folder / "idle_status.json").write_text(json.dumps(status, indent=2), encoding="utf-8")
                print(json.dumps(metadata), flush=True)
                print(json.dumps(status), flush=True)
                return
            v = request(0x27, 3598335)
            if not int(v[41]) & 2 or v[38] != 1 or abs(v[40] - 3.598335) > 0.000002:
                raise RuntimeError("RAM electrical reference readback mismatch")
            deadline = time.monotonic() + 2.0
            while not v[16] or not v[53] or abs(v[52]) > 0.05:
                if time.monotonic() >= deadline:
                    raise RuntimeError("stationary, valid encoder required")
                link.pump(0.025)
                v = link.latest()
            if v[21] or v[55] or v[31] != 2 or not 22 < v[30] < 26:
                raise RuntimeError("idle and normal bus required before pulse")
            origin = int(v[15])
            initial_bus = v[30]
            initial_electrical_angle = v[43]
            seen = len(link.frames)
            pending = True
            sent = time.monotonic()
            request(0x19, iq_ma)
            link.pump(0.65)
            frames = [f for f in link.frames[seen:] if int(f["values"][27]) == seq]
            active = [f for f in frames if f["values"][21]]
            final = frames[-1]["values"]
            if final[21]:
                raise RuntimeError("firmware stop not confirmed")
            pending = False
            rows = []
            for frame in active:
                v = frame["values"]
                a, b, c = v[12:15]
                alpha = (2 * a - b - c) / 3
                beta = (b - c) / math.sqrt(3)
                angle = v[43]
                rows.append({"host_ms_after_request": (frame["t_monotonic"] - sent) * 1000,
                             "id_A": alpha * math.cos(angle) + beta * math.sin(angle),
                             "iq_A": -alpha * math.sin(angle) + beta * math.cos(angle),
                             "travel_count": (int(v[15]) - origin + 8192) % 16384 - 8192,
                             "motor_speed_rad_s": v[52]})
            report = {**metadata, "test": args.test, "id_target_A": args.step_target_ma / 1000 if args.test == "D-step" else 0.25 if args.test == "noise-C" else 0.5 if iq_ma == 0 else 0,
                      "fast_trace_enabled": args.fast_trace,
                      "iq_target_A": 0 if args.test == "D-step" or args.test.startswith("noise-") else iq_ma / 1000, "offset_rad": final[40],
                      "initial_encoder_count": origin,
                      "initial_motor_angle_rad": origin * math.tau / 16384,
                      "initial_electrical_angle_rad": initial_electrical_angle,
                      "initial_bus_V": initial_bus,
                      "stop": int(final[32]), "fault": int(final[55]),
                      "final_travel_count": (int(final[15]) - origin + 8192) % 16384 - 8192,
                      "active": rows}
            (folder / "summary.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
            print(json.dumps(report), flush=True)
            expected_stops = (6,) if args.test == "D-step" else (6, 15)
            if (not active and args.test != "noise-A") or report["fault"] or report["stop"] not in expected_stops:
                raise RuntimeError("pulse requires review")
        finally:
            if pending:
                port.write(command_frame(0x30, (seq + 1) % 256, 0))
                link.pump(0.2)
            link.close()


if __name__ == "__main__":
    main()
