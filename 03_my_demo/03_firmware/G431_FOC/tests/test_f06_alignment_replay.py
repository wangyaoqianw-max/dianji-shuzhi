import json
import math
import subprocess
import tempfile
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parents[1]
DEMO = FIRMWARE.parents[1]
RAD_PER_COUNT = math.tau / 16384
POLE_PAIRS = 14
OUTBOUND, RETURN, DONE, REJECTED, TIMED_OUT = range(1, 6)


def run(executable, samples, direction=1):
    rows = [str(direction)]
    rows.extend(f"{ms} {position} {raw}" for ms, position, raw in samples)
    result = subprocess.run(
        [str(executable)], input="\n".join(rows), text=True, capture_output=True, check=True
    )
    return [(int(ms), int(stage), float(reference))
            for ms, stage, reference in (line.split() for line in result.stdout.splitlines())]


def historical_samples(filename, old_stop, old_fault, old_reference):
    path, = (DEMO / "01_AI_and_plan").rglob(filename)
    trace = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
    first_index = next(i for i, row in enumerate(trace) if row["values"][21] == 1)
    first = trace[first_index]
    last_index = next(i for i in range(first_index + 1, len(trace))
                      if trace[i]["values"][32] == old_stop)
    last = trace[last_index]["values"]
    assert last[55] == old_fault and bool(int(last[41]) & 2) == old_reference
    active = trace[first_index:last_index]

    # 遥测约 40 Hz。用零阶保持送入 1 ms 状态机，沿用实测位移和相对时间。
    # 历史固件没有去程阶段，先以起始读数建立基准，再将带电段注入去程。
    # 原试验停机后的保持值是假设，用于单独验证静止后仍会因行程不足而被拒绝。
    samples = [(round((row["t_s"] - first["t_s"]) * 1000), row["values"])
               for row in active]
    travel = max(abs(values[15] - first["values"][15]) for _, values in samples)
    index = 0
    for ms in range(3200):
        while index + 1 < len(samples) and samples[index + 1][0] <= ms - 952:
            index += 1
        values = samples[index][1]
        yield ms, values[19], values[20]
    print(f"{filename}: 原 stop={old_stop}，带电段最大位移 {travel:.0f} counts")


def synthetic_samples(direction, return_error=0.0, creep=False):
    # 起始电角度接近 2π，覆盖跨零的圆周平均和差值。
    raw_zero = math.tau - 0.02
    for ms in range(6600):
        if ms < 952:
            angle = 0.0
        elif ms < 2204 or creep:
            angle = math.pi / 3 * min((ms - 952) / 500, 1.0)
            if creep and ms > 1452:
                angle += ((ms - 1452) // 200) * RAD_PER_COUNT * POLE_PAIRS
        else:
            fraction = min((ms - 2204) / 500, 1.0)
            angle = (1 - fraction) * math.pi / 3 + fraction * return_error
        count = round(direction * angle / (POLE_PAIRS * RAD_PER_COUNT))
        position = count * RAD_PER_COUNT
        yield ms, position, (raw_zero + position * POLE_PAIRS) % math.tau


def main():
    with tempfile.TemporaryDirectory() as directory:
        output = Path(directory) / "f06_alignment_replay.exe"
        app = FIRMWARE / "01_application"
        subprocess.run(
            ["gcc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(app),
             "-I", str(FIRMWARE / "03_platform/platform_common"),
             str(app / "f06_alignment.c"), str(Path(__file__).with_name("f06_alignment_replay.c")),
             "-lm", "-o", str(output)],
            check=True,
        )
        for fixture in [("f06_alignment_after_signfix.jsonl", 9, 16, False),
                        ("deg90_200mA.jsonl", 8, 0, True)]:
            events = run(output, historical_samples(*fixture))
            assert [stage for _, stage, _ in events] == [OUTBOUND, REJECTED], events
            print(f"  去程拒绝，t={events[-1][0]} ms，未生成候选零偏")

        for direction in (1, -1):
            events = run(output, synthetic_samples(direction), direction)
            assert [stage for _, stage, _ in events] == [OUTBOUND, RETURN, DONE], events
            assert math.isclose(events[-1][2], -0.02, abs_tol=1e-5), events
        events = run(output, synthetic_samples(-1))
        assert [stage for _, stage, _ in events] == [OUTBOUND, REJECTED], events
        events = run(output, synthetic_samples(1, return_error=0.2))
        assert [stage for _, stage, _ in events] == [OUTBOUND, RETURN, REJECTED], events
        events = run(output, synthetic_samples(1, creep=True))
        assert [stage for _, stage, _ in events] == [OUTBOUND, TIMED_OUT], events
        print("合成回归通过：正反编码器方向、跨零、方向错误、回程不到位、持续爬行")


if __name__ == "__main__":
    main()
