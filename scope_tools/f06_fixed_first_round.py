"""One explicitly requested F06 experiment per run. Replay never opens a port."""
import argparse
import json
import math
from pathlib import Path
from statistics import mean
import tempfile
import time


def ntc_temperature_c(raw, beta):
    if not 0 < raw < 4095:
        return None
    resistance_ratio = raw / (4095.0 - raw)
    return 1.0 / (1.0 / 298.15 + math.log(resistance_ratio) / beta) - 273.15


def summarize_basic_zero(samples):
    times = [sample["elapsed_ms"] for sample in samples]
    if len(times) != 360 or times[0] not in (0, 1) or times[1:] != list(range(5, 1800, 5)):
        raise ValueError("incomplete 1.8 s calibration capture")
    anchor = samples[0]["raw"]
    windows = [[(row["raw"] - anchor + 8192) % 16384 - 8192
                for row in samples if end - 100 <= row["elapsed_ms"] < end]
               for end in (600, 900, 1200, 1500, 1800)]
    initial, high, return_a, low, return_b = [mean(window) for window in windows]
    spans = [max(window) - min(window) for window in windows]
    step = high - initial
    approach_a = return_a - high
    approach_b = return_b - low
    separation = (return_b - return_a + 8192) % 16384 - 8192
    ideal = 16384 / (14 * 6)
    direction = 1 if step > 0 else -1
    result = {"hold_spans_count": spans, "step_count": step, "ideal_step_count": ideal,
              "step_error_count": abs(step) - ideal,
              "return_a_count": (anchor + return_a) % 16384,
              "return_b_count": (anchor + return_b) % 16384,
              "approach_counts": [approach_a, approach_b],
              "return_b_minus_a_count": separation,
              "half_separation_electrical_deg": abs(separation) * 14 * 180 / 16384,
              "candidate_available": False}
    if max(spans[2], spans[4]) > 4 or step == 0 or not (
            direction * approach_a < 0 < direction * approach_b):
        return result

    angles = [math.tau * (anchor + position) / 16384
              for window in (windows[2], windows[4]) for position in window]
    mechanical = math.atan2(sum(map(math.sin, angles)), sum(map(math.cos, angles))) % math.tau
    offset = (direction * 14 * mechanical - math.pi / 2) % math.tau
    return {**result, "candidate_available": True, "encoder_direction": direction,
            "mechanical_alignment_rad": mechanical,
            "mechanical_alignment_count": mechanical * 16384 / math.tau,
            "firmware_subtract_offset_rad": offset,
            "additive_offset_rad": (-offset) % math.tau}


def summarize_map(samples, origin, steps=4):
    times = [sample["elapsed_ms"] for sample in samples]
    if (len(times) != 600 or times[0] not in (0, 1) or times[-1] != 2995 or
            any(b - a != 5 and (i, a, b) != (0, 1, 5)
                for i, (a, b) in enumerate(zip(times, times[1:])))):
        raise ValueError("incomplete 200 Hz map capture")
    positions = [(sample["raw"] - origin + 8192) % 16384 - 8192 for sample in samples]
    ends = list(range(600, 3001, 1200 // steps))
    window = 150 if steps == 4 else 100
    windows = [[(t, p) for t, p in zip(times, positions)
                if (ends[i - 1] if i else 0) <= t < end] for i, end in enumerate(ends)]
    centers = [mean(p for t, p in rows if t >= end - window)
               for rows, end in zip(windows, ends)]
    ideal_slope = 16384 / (14 * 360)
    x = range(0, 60 * steps + 1, 60)
    middle = mean(x)

    def fit(y):
        slope = sum((a - middle) * b for a, b in zip(x, y)) / sum((a - middle)**2 for a in x)
        intercept = mean(y) - slope * middle
        return {"slope_count_per_deg": slope, "intercept_count": intercept,
                "residual_counts": [b - (intercept + slope * a) for a, b in zip(x, y)]}

    forward, reverse = centers[:steps + 1], centers[2 * steps:steps - 1:-1]
    return {
        "ideal_slope_count_per_deg": ideal_slope,
        "forward_fit": fit(forward), "reverse_fit": fit(reverse),
        "initial_alignment_count": centers[0],
        "peak_displacement_from_pre_enable_count": max(map(abs, positions)),
        "closure_count": centers[-1] - centers[0],
        "forward_excursion_count": centers[steps] - centers[0],
        "return_excursion_count": centers[steps] - centers[-1],
        "settle_ms": [next((t - (ends[i - 1] if i else 0) for j, (t, _) in enumerate(rows)
                            if all(abs(p - centers[i]) <= 1 for _, p in rows[j:])), None)
                      for i, rows in enumerate(windows)],
        "positions": [
            {"angle_deg": 90 + angle, "forward_count": f, "reverse_count": r,
             "forward_minus_reverse_count": f - r if angle != x[-1] else None,
             "mean_error_from_ideal_count": (f + r) / 2 - centers[0] - angle * ideal_slope
             if angle != x[-1] else None,
             **({"forward_zero_offset_deg": ((origin + f) / ideal_slope - (90 + angle)) % 360,
                 "reverse_zero_offset_deg": ((origin + r) / ideal_slope - (90 + angle)) % 360}
                if steps == 6 else {})}
            for angle, f, r in zip(x, forward, reverse)
        ],
    }


def summarize(frames, seq):
    rows = [f["values"] for f in frames if f["values"][27] == seq]
    if not rows:
        return {"state": "unknown"}
    if rows[0][28] != 0:
        return {"state": "rejected", "reply": rows[0][28], "mask": int(rows[0][54]) or None}
    active = [v for v in rows if v[21] == 1]
    result = {"state": "accepted", "active_frames": len(active),
              "stop": int(rows[-1][32]), "fault": int(rows[-1][55])}
    if not active:
        result["state"] = "unobserved"
        return result
    baseline = [f["values"] for f in frames[:next(i for i,f in enumerate(frames)
                if f["values"][27] == seq)] if f["values"][21] == 0]
    origin = int((baseline or active)[-1][15])
    delta = [(int(v[15]) - origin + 8192) % 16384 - 8192 for v in active]
    result.update(origin=origin, travel_counts=[min(delta), max(delta)],
                  end_delta=(int(rows[-1][15])-origin+8192)%16384-8192,
                  active_peak_A=[max(abs(v[i]) for v in active) for i in (12,13,14)])
    if baseline:
        result["baseline_peak_A"] = [max(abs(v[i]) for v in baseline) for i in (12,13,14)]
    result["temperature_c_estimated"] = {}
    for name, channel, beta in (("board", 3, 3380.0), ("motor", 4, 3950.0)):
        readings = [ntc_temperature_c(v[channel], beta) for v in active]
        if all(value is not None for value in readings):
            result["temperature_c_estimated"][name] = {
                "first": readings[0], "last": readings[-1],
                "min": min(readings), "max": max(readings),
            }
        else:
            result["temperature_c_estimated"][name] = None
    # Discard the ramp and one extra serial frame before estimating tracking.
    dq = []
    for v in active[6:]:
        a,b,c = v[12:15]
        vector = complex((2*a-b-c)/3, (b-c)/math.sqrt(3))
        dq.append(vector * complex(math.cos(v[22]), -math.sin(v[22])))
    if dq:
        result["hold_dq_A"] = [mean(z.real for z in dq), mean(z.imag for z in dq)]
    if rows[-1][21] == 0 and (result["fault"] or result["stop"] in (7,9,16,19)):
        result["state"] = "fault"
    if rows[-1][21] == 0 and result["stop"] in (14,15,18) and not result["fault"]:
        result["state"] = "completed"
    return result


def read_stop_trace(request):
    def read(index):
        v = request(0x1e, index)
        if v[28] != 0:
            raise RuntimeError("stop trace unsupported or rejected")
        return int(v[54])

    generation, fault = read(12), read(13)
    trace = {"generation": generation, "driver_latched": bool(fault)}
    for i, name in enumerate(("entry", "moe_off", "sleep", "before_unmask", "first_fault")):
        if not (fault if i == 4 else generation):
            continue
        lo, hi, cl, ch, flags = [read(14 + i*5 + k) for k in range(5)]
        trace[name] = dict(ms=lo | hi << 16, cycles=cl | ch << 16,
                           pb10=flags & 1, pb11=(flags >> 1) & 1,
                           pending=(flags >> 2) & 1, moe=(flags >> 3) & 1)
        if i == 4:
            trace[name].update(running=bool(flags & 16), stop=flags >> 8)
    if (generation, fault) != (read(12), read(13)):
        raise RuntimeError("trace changed during read")
    return trace


def execute(args):
    import serial
    from f06_closed_loop_retest import Link
    from run_sign_diagnostic import command_frame

    root = Path(__file__).resolve().parent / "query_logs"
    root.mkdir(exist_ok=True)
    folder = Path(tempfile.mkdtemp(dir=root, prefix=time.strftime("cal_%Y%m%d_%H%M%S_")))
    print(folder, flush=True)
    report = {"request": vars(args), "state": "precheck", "events": []}
    with serial.Serial(args.port, 115200, timeout=0.015, write_timeout=0.2) as port:
        link = Link(port, folder / "telemetry.bin")
        pending = False
        sequence = 0

        def request(op, value):
            nonlocal sequence
            sequence = (sequence + 1) % 256
            first = len(link.frames)
            data = command_frame(op, sequence, value)
            report["events"].append([time.monotonic(), op, sequence, value])
            port.write(data)
            deadline = time.monotonic() + 0.4
            while time.monotonic() < deadline:
                link.pump(0.012)
                for frame in link.frames[first:]:
                    v = frame["values"]
                    if len(v) == 62 and v[27] == sequence:
                        return v
            raise RuntimeError("missing ACK, do not retry automatically")

        def check_idle():
            deadline = time.monotonic() + 15.0
            while True:
                if check_idle_window():
                    return
                if time.monotonic() >= deadline:
                    raise RuntimeError("encoder speed did not settle")
                link.pump(0.03)

        def check_idle_window():
            rows = link.frames[-12:]
            if len(rows) < 12 or time.monotonic() - rows[-1]["t_monotonic"] > 0.1:
                raise RuntimeError("missing live baseline")
            for frame in rows:
                v = frame["values"]
                if not (len(v) == 62 and v[16] == v[53] == 1 and v[21] == v[55] == 0
                        and 22 < v[30] < 26 and v[31] == 2 and v[32] in (0,14,15,17,18)):
                    raise RuntimeError("baseline not ready")
            speed_limit = 0.08 if args.ma >= 500 else 0.05
            if args.ma >= 500:
                origin = int(rows[0]["values"][15])
                positions = [(int(frame["values"][15]) - origin + 8192) % 16384 - 8192
                             for frame in rows]
                if max(positions) - min(positions) > 1:
                    return False
            return all(abs(frame["values"][52]) <= speed_limit for frame in rows)

        try:
            link.pump(1.1)
            if args.diag_only:
                if not link.frames or len(link.latest()) != 62 or link.latest()[21] != 0:
                    raise RuntimeError("idle telemetry required")
                sequence = (int(link.latest()[27]) + 1) % 256
                report["trace"] = read_stop_trace(request)
                report["state"] = "diagnostic_only"
                return
            check_idle()
            sequence = (int(link.latest()[27]) + 1) % 256
            # Older images reject this read-only query.
            if request(0x1e, 0)[28] != 0:
                raise RuntimeError("diagnostics unsupported")
            mapping = args.sweep and args.hold in (304, 305)
            turn = args.sweep and args.hold == 306
            basic_zero = args.sweep and args.hold == 308
            if (mapping or turn) and request(0x1e, 46)[28] != 0:
                raise RuntimeError("map firmware required")
            if turn or (mapping and args.hold == 305):
                limit_reply = request(0x1e, 47)
                if limit_reply[28] != 0 or limit_reply[54] != 1792:
                    raise RuntimeError("360 degree map displacement limit mismatch")
            if turn:
                def turn_state():
                    replies = [request(0x1e, i) for i in (48, 49, 50)]
                    if any(v[28] != 0 for v in replies) or replies[2][54] != 0:
                        raise RuntimeError("turn state missing or inhibited")
                    return [int(v[54]) for v in replies[:2]]

                report["turn_before"] = turn_state()
                if report["turn_before"][0] != args.turn_index - 1:
                    raise RuntimeError("unexpected turn segment index")
                report["idle_temperature_c"] = [ntc_temperature_c(link.latest()[i], beta)
                                                for i, beta in ((3, 3380.0), (4, 3950.0))]
                if any(t is None or t > limit for t, limit in zip(report["idle_temperature_c"], args.thermal_limit)):
                    raise RuntimeError("turn thermal precheck failed")
            for op in ((0x40,) if mapping or turn else (0x50, 0x40)):
                for i, gain in enumerate((725,1382300,725,1382300)):
                    v = request(op+i, gain if op == 0x50 else 0)
                    if v[28] != 0 or v[54] != gain:
                        raise RuntimeError("gain check failed")
            check_idle()
            if args.ma > 1000:
                current_bits = (3 << 21) | ((args.ma - 1000) // 250 << 9)
            else:
                current_bits = ((args.ma // 250 - 1) << 21 if args.ma >= 500
                                else (args.ma // 100) << 9)
            packed = args.ma if args.scan else args.angle | current_bits | (args.hold << 12)
            if args.steps:
                packed |= 1 << 23
            if args.sweep:
                packed |= 1 << 24
            pending = True
            reply = request(0x1d if args.scan else 0x1c, packed)
            pulse_seq = sequence
            report["sequence"] = pulse_seq
            if reply[28] != 0:
                pending = False
                report.update(summarize(link.frames, pulse_seq))
            else:
                if reply[54] != packed:
                    raise RuntimeError("request readback mismatch")
                duration = 1.8 if turn or basic_zero else 3.0 if mapping else args.hold * 0.01 if args.sweep and args.hold != 400 else 0.5
                deadline = time.monotonic() + (15.3 if args.scan else duration + 0.4)
                while time.monotonic() < deadline:
                    link.pump(0.02)
                    v = link.latest()
                    if time.monotonic() - link.frames[-1]["t_monotonic"] > 0.12:
                        raise RuntimeError("telemetry stale")
                    if v[27] != pulse_seq:
                        raise RuntimeError("command sequence changed")
                    if v[21] == 0 and (v[32] or v[55]):
                        pending = False
                        break
                    if v[31] != 2 or not v[16] or not v[53] or v[55]:
                        raise RuntimeError("feedback or bus fault")
                if pending:
                    raise RuntimeError("no confirmed stop")
                link.pump(0.65)
                report.update(summarize(link.frames, pulse_seq))
            diag = {}
            report["diagnostics"] = diag
            for index in range(12):
                v = request(0x1e, index)
                if v[28] != 0:
                    raise RuntimeError("diagnostic read failed")
                diag[index] = int(v[54])
            if turn:
                first = request(0x1e, 51)
                if first[28] == 0:
                    fields = []
                    for index in range(52, 60):
                        v = request(0x1e, index)
                        if v[28] != 0:
                            raise RuntimeError("encoder diagnostic read failed")
                        fields.append(int(v[54]))
                    word, meta, elapsed, lo, hi, mismatches, recovered, worst = fields
                    report["encoder_diagnostics"] = {
                        "reason": int(first[54]), "high": word & 255, "low": (word >> 8) & 255,
                        "high_again": (word >> 16) & 255, "stage": meta & 15,
                        "spi_result": (meta >> 4) & 15, "retries": (meta >> 8) & 255,
                        "status": (meta >> 16) & 255, "start_cycles": lo | (hi << 16),
                        "elapsed_cycles": elapsed, "coherence_mismatches_since_boot": mismatches,
                        "recovered_samples_since_boot": recovered, "max_elapsed_cycles_since_boot": worst,
                    }
            if args.sweep:
                count = int(request(0x1e, 45)[54])
                samples = []
                for index in range(count):
                    v = request(0x1e, 100 + index)
                    if v[28] != 0:
                        raise RuntimeError("sweep buffer read failed")
                    raw = int(v[54])
                    v = request(0x1e, 1000 + index)
                    if v[28] != 0:
                        raise RuntimeError("sweep timestamp read failed")
                    samples.append({"elapsed_ms": int(v[54]), "raw": raw})
                report["sweep_samples"] = samples
                if basic_zero:
                    if report["state"] != "completed" or report["stop"] != 14:
                        raise RuntimeError("basic zero calibration stopped early")
                    report["basic_zero"] = summarize_basic_zero(samples)
                if turn:
                    if report["state"] != "completed" or report["stop"] != 14:
                        raise RuntimeError("turn segment stopped early")
                    stamps = [s["elapsed_ms"] for s in samples]
                    if (len(stamps) != 360 or stamps[0] not in (0, 1) or
                            stamps[1:] != list(range(5, 1800, 5))):
                        raise RuntimeError("incomplete turn segment samples")
                    origin_reply = request(0x1e, 46)
                    if origin_reply[28] != 0 or not 0 <= origin_reply[54] < 16384:
                        raise RuntimeError("turn origin unavailable")
                    origin = int(origin_reply[54])
                    positions = [(s["raw"] - origin + 8192) % 16384 - 8192 for s in samples]
                    centers = [mean(p for t, p in zip(stamps, positions) if end - 100 <= t < end)
                               for end in range(600, 1801, 200)]
                    n, pos = turn_state()
                    if n != args.turn_index:
                        raise RuntimeError("turn segment index changed")
                    idle_raw = int(link.latest()[15])
                    idle = (idle_raw - origin + 8192) % 16384 - 8192
                    report["turn_segment"] = {"index": n, "origin_raw": origin,
                        "steady_positions_count": centers, "alignment_count": centers[0],
                        "energized_scan_count": centers[-1] - centers[0],
                        "release_count": idle - centers[-1], "idle_raw": idle_raw,
                        "cumulative_count_after_readout": pos}
                    peak_temp = [report["temperature_c_estimated"][name] for name in ("board", "motor")]
                    if any(v is None or v["max"] > limit for v, limit in zip(peak_temp, args.thermal_limit)):
                        raise RuntimeError("turn thermal limit reached")
                    if (abs(centers[0]) >= 384 or abs(idle - centers[-1]) > 100 or
                            not 1000 <= centers[-1] - centers[0] <= 1300 or
                            any(b <= a for a, b in zip(centers, centers[1:]))):
                        raise RuntimeError("turn continuity requires review")
                if mapping:
                    if report["state"] != "completed" or report["stop"] != 14:
                        raise RuntimeError("map did not finish by normal timeout")
                    origin_reply = request(0x1e, 46)
                    if origin_reply[28] != 0 or not 0 <= origin_reply[54] < 16384:
                        raise RuntimeError("protection origin read failed")
                    report["map_origin_raw"] = int(origin_reply[54])
                    steps = 4 if args.hold == 304 else 6
                    report[f"map_{60 * steps}"] = summarize_map(samples, report["map_origin_raw"], steps)
            if report["state"] == "completed" and report["stop"] not in ((18,) if args.scan else (14,15)):
                report["state"] = "unexpected_stop"
            if report["state"] != "completed":
                raise RuntimeError("review run before proceeding")
        except Exception as exc:
            report["error"] = str(exc)
            raise
        finally:
            try:
                if pending:
                    report["state"] = "unknown"
                    port.write(command_frame(0x30, (sequence+1)%256, 0))
                    link.pump(0.25)
            finally:
                link.close()
                with (folder/"telemetry.jsonl").open("x", encoding="utf8") as out:
                    for f in link.frames:
                        print(json.dumps(f), file=out)
                (folder/"summary.json").write_text(json.dumps(report, indent=2), encoding="utf8")
                print(report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("angle", type=int, nargs="?", choices=range(360), metavar="ANGLE")
    parser.add_argument("--diag-only", action="store_true")
    parser.add_argument("--scan", action="store_true")
    parser.add_argument("--steps", action="store_true")
    parser.add_argument("--sweep", action="store_true")
    parser.add_argument("--ma", type=int, choices=(100, 200, 300, 500, 750, 1000, 1250, 1500), default=100)
    parser.add_argument("--hold", type=int, choices=range(1,501), default=500, metavar="MS")
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--replay", type=str)
    parser.add_argument("--seq", type=int)
    parser.add_argument("--turn-index", type=int, choices=range(1, 15))
    parser.add_argument("--thermal-limit", nargs=2, type=float, metavar=("BOARD", "MOTOR"))
    args = parser.parse_args()
    if args.sweep and ((args.angle, args.scan, args.steps, args.diag_only, args.replay) != (
            90, False, False, False, None) or args.ma not in (1000, 1250, 1500)
            or args.hold not in (100, 200, 300, 301, 302, 303, 304, 305, 306, 308, 400)
            or (args.hold in (304, 305, 306, 308) and args.ma != 1500)):
        parser.error("invalid sweep configuration")
    if args.sweep and args.hold == 306 and (args.turn_index is None or args.thermal_limit is None):
        parser.error("turn segment requires an index and two thermal limits")
    if args.steps and (args.angle, args.ma, args.hold, args.scan, args.diag_only, args.replay) != (
            90, 1000, 400, False, False, None):
        parser.error("--steps requires 90 --ma 1000 --hold 400")
    if args.diag_only:
        if args.scan or args.angle is not None or args.replay:
            parser.error("--diag-only cannot be combined with a run or replay")
        execute(args)
    elif args.replay:
        if args.seq is None:
            parser.error("--seq required")
        print(summarize([json.loads(l) for l in Path(args.replay).read_text().splitlines()], args.seq))
    elif args.scan == (args.angle is not None):
        parser.error("choose ANGLE or --scan")
    else:
        if args.scan and args.ma > 300:
            parser.error("extended current is limited to fixed pulses")
        execute(args)
