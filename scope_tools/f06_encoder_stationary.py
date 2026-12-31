"""Evaluate candidate F06 start checks from the disabled encoder trace."""

import argparse
import csv
import json
import math
import struct
from collections import Counter, deque
from pathlib import Path

CLOCK_HZ = 170_000_000
MAX_GAP = CLOCK_HZ * 3 // 2000
COUNTS = 16384
RAD_PER_COUNT = math.tau / COUNTS
START_SPEED = 0.05
RECORD = struct.Struct("<IfHBB")


def compare(samples, *, decision_cycles=None):
    history = deque()
    previous_raw = None
    previous_tick = None
    position = 0
    for tick, speed, raw, flags, status in samples:
        valid = bool(flags & 1)
        interval = (tick - previous_tick) & 0xFFFFFFFF if previous_tick is not None else None
        delta = None
        if valid and interval is not None and 0 < interval <= MAX_GAP:
            delta = (raw - previous_raw + COUNTS // 2) % COUNTS - COUNTS // 2
            position += delta
        else:
            history.clear()
            position = 0
        if valid:
            history.append((tick, position))
            while len(history) > 1 and ((tick - history[1][0]) & 0xFFFFFFFF) >= CLOCK_HZ // 10:
                history.popleft()
        previous_tick, previous_raw = (tick, raw) if valid else (None, None)
        row = dict(cycles=tick, count=raw, encoder_status=status, valid=valid, speed_valid=bool(flags & 2),
                   dt_us=interval * 1e6 / CLOCK_HZ if valid and interval is not None else None,
                   delta_count=delta, raw_speed_rad_s=delta * RAD_PER_COUNT * CLOCK_HZ / interval
                   if delta is not None else None, firmware_speed_rad_s=speed,
                   instantaneous_over=abs(speed) > START_SPEED if valid and flags & 2 else None)
        # An explicit decision timestamp is used for the final sample in stale-data replay.
        fresh = decision_cycles is None or (
            ((decision_cycles - tick) & 0xFFFFFFFF) <= CLOCK_HZ // 200)
        for ms in (50, 100):
            target = CLOCK_HZ * ms // 1000
            window = []
            for past_tick, past_count in reversed(history):
                elapsed = (tick - past_tick) & 0xFFFFFFFF
                window.append(past_count)
                if elapsed >= target:
                    break
            complete = fresh and bool(window) and elapsed >= target
            span = max(window) - min(window) if complete else None
            window_speed = (position - window[-1]) * RAD_PER_COUNT * CLOCK_HZ / elapsed if complete else None
            row[f"speed_{ms}ms"] = window_speed
            row[f"span_{ms}ms"] = span
            for limit in (1, 2, 4):
                row[f"accept_{ms}ms_{limit}count"] = abs(window_speed) <= START_SPEED and span <= limit if complete else None
        yield row


def self_test():
    def sequence(counts, start=0):
        return [((start + i * CLOCK_HZ // 1000) & 0xFFFFFFFF, 0.0, count % COUNTS, 3, 0)
                for i, count in enumerate(counts)]

    def final(counts, start=0):
        return list(compare(sequence(counts, start)))[-1]

    stationary = final([8271 + (i % 2) for i in range(101)])
    assert stationary["accept_100ms_1count"]
    assert not final([i // 5 for i in range(101)])["accept_100ms_4count"]
    slow = final([min(i // 25, 4) for i in range(101)])
    assert not slow["accept_100ms_2count"] and slow["accept_100ms_4count"]
    fast = final([i // 7 for i in range(51)])
    assert fast["speed_50ms"] > START_SPEED and not fast["accept_50ms_4count"]
    assert not final([min(i, 100-i) // 5 for i in range(101)])["accept_100ms_4count"]
    assert final([16383 + i % 2 for i in range(101)], 0xFFFFFFFF - CLOCK_HZ // 20)["accept_100ms_1count"]
    samples = sequence([8271] * 101)
    for changed in ((samples[-1][0], 0.0, 8271, 0, 0),
                    (samples[-1][0] + CLOCK_HZ // 100, 0.0, 8271, 3, 0)):
        assert list(compare([*samples[:-1], changed]))[-1]["accept_50ms_1count"] is None
    assert final([8271] * 50)["accept_50ms_1count"] is None
    assert sum(abs(row["delta_count"]) for row in list(compare(sequence([16383, 0, 16383])))[1:]) == 2
    for direction in (-1, 1):
        for span in (3, 4, 5):
            counts = [16383 + direction * (span * i // 100) for i in range(101)]
            row = final(counts)
            assert row["span_100ms"] == span
            assert row["accept_100ms_4count"] == (span <= 4)
            assert math.isclose(row["speed_100ms"], direction * span * RAD_PER_COUNT / 0.1)
        stopped = [8271 + direction * min(i, 20) for i in range(121)]
        rows = list(compare(sequence(stopped)))
        assert not rows[115]["accept_100ms_4count"] and rows[120]["accept_100ms_4count"]
    round_trip = [8271 + min(i, 100 - i) // 10 for i in range(101)]
    row = final(round_trip)
    assert row["speed_100ms"] == 0 and row["span_100ms"] == 5 and not row["accept_100ms_4count"]
    assert final([8271] * 100)["accept_100ms_4count"] is None
    assert final([8271] * 101)["accept_100ms_4count"]
    recovered = samples.copy()
    recovered[40] = (recovered[40][0], 0.0, 8271, 0, 0)
    recovered.extend(sequence([8271] * 41, start=101 * CLOCK_HZ // 1000))
    rows = list(compare(recovered))
    assert rows[140]["accept_100ms_4count"] is None and rows[141]["accept_100ms_4count"]
    wrap = sequence([8271] * 101, start=0xFFFFFFFF - 102 * CLOCK_HZ // 1000)
    last_tick = wrap[-1][0]
    for offset in (-1, 0, 1):
        decision = (last_tick + CLOCK_HZ // 200 + offset) & 0xFFFFFFFF
        row = list(compare(wrap, decision_cycles=decision))[-1]
        assert row["accept_100ms_4count"] is (True if offset <= 0 else None)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("captures", type=Path, nargs="*")
    parser.add_argument("--self-test", action="store_true")
    args = parser.parse_args()
    if args.self_test:
        self_test()
        print("Synthetic scenario checks passed")
    for capture in args.captures:
        rows = list(compare(RECORD.iter_unpack(capture.read_bytes())))
        if not rows:
            parser.error(f"empty capture: {capture}")
        with capture.with_suffix(".csv").open("x", encoding="utf-8", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        stats = {key: dict(Counter(str(row[key]) for row in rows)) for key in rows[0]
                 if key.startswith("accept_") or key == "instantaneous_over"}
        print(json.dumps({"capture": str(capture), "samples": len(rows), "candidates": stats}))
