"""One explicitly requested F06 experiment per run. Replay never opens a port."""
import argparse
import json
import math
from pathlib import Path
from statistics import mean
import tempfile
import time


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
            rows = link.frames[-12:]
            if len(rows) < 12 or time.monotonic() - rows[-1]["t_monotonic"] > 0.1:
                raise RuntimeError("missing live baseline")
            for frame in rows:
                v = frame["values"]
                if not (len(v) == 62 and v[16] == v[53] == 1 and v[21] == v[55] == 0
                        and 22 < v[30] < 26 and v[31] == 2 and v[32] in (0,14,15,17,18)
                        and abs(v[52]) <= 0.05):
                    raise RuntimeError("baseline not ready")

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
            for op in (0x50, 0x40):
                for i, gain in enumerate((725,1382300,725,1382300)):
                    v = request(op+i, gain if op == 0x50 else 0)
                    if v[28] != 0 or v[54] != gain:
                        raise RuntimeError("gain check failed")
            check_idle()
            packed = args.ma if args.scan else args.angle | ((args.ma//100)<<9) | (args.hold<<12)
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
                deadline = time.monotonic() + (15.3 if args.scan else 0.9)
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
    parser.add_argument("--ma", type=int, choices=(100,200,300), default=100)
    parser.add_argument("--hold", type=int, choices=range(1,501), default=500, metavar="MS")
    parser.add_argument("--port", default="COM8")
    parser.add_argument("--replay", type=str)
    parser.add_argument("--seq", type=int)
    args = parser.parse_args()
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
        execute(args)
