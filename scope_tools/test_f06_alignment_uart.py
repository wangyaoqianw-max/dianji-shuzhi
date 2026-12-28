"""Offline checks for the serial recorder. No serial port is opened."""

import json
import queue
import socket
import struct
import tempfile
import unittest
from pathlib import Path

from capture_justfloat import TAIL
from f06_alignment_uart import capture
from run_sign_diagnostic import command_frame


class SimulatedSerial:
    def __init__(self, operator, *, trigger_at=1.3, token="START", stop=8,
                 ack=0, terminal_at=6.6, channels=62, silent_after=None):
        self.operator = operator
        self.trigger_at = trigger_at
        self.token = token
        self.stop = stop
        self.ack = ack
        self.terminal_at = terminal_at
        self.channels = channels
        self.silent_after = silent_after
        self.now = 0.0
        self.started = None
        self.writes = []
        self.raw = bytearray()
        self.remainder = b""
        self.sequence = 255

    @property
    def in_waiting(self):
        return len(self.remainder)

    def read(self, size):
        if self.remainder:
            data, self.remainder = self.remainder[:size], self.remainder[size:]
        else:
            self.now += 0.025
            if self.trigger_at is not None and self.now >= self.trigger_at:
                self.operator.put(self.token)
                self.trigger_at = None
            if (self.started is not None and self.silent_after is not None
                    and self.now - self.started >= self.silent_after):
                return b""
            values = [0.0] * self.channels
            values[16] = values[44] = values[53] = 1
            values[27] = self.sequence
            values[30], values[31] = 24.0, 2
            if self.started is not None:
                elapsed = self.now - self.started
                if self.ack is not None:
                    values[27] = self.writes[0][2]
                    values[28] = self.ack
                if self.ack in (0, None):
                    if elapsed < self.terminal_at:
                        values[21] = values[26] = 1
                        values[23:26] = [0.51, 0.49, 0.49]
                    elif self.stop:
                        values[32] = self.stop
                        values[40], values[41], values[55] = (
                            (1.25, 2, 0) if self.stop == 8 else (0, 0, 17)
                        )
            packet = struct.pack(f"<{self.channels}f", *values) + TAIL
            data, self.remainder = packet[:size], packet[size:]
        self.raw.extend(data)
        return data

    def write(self, data):
        self.writes.append(data)
        self.started = self.now
        return len(data)


class F06AlignmentUARTTest(unittest.TestCase):
    def session(self, **options):
        operator = queue.Queue()
        sim = SimulatedSerial(operator, **options)
        with tempfile.TemporaryDirectory() as directory, socket.socket(
            socket.AF_INET, socket.SOCK_DGRAM
        ) as fluxscope, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp:
            out = Path(directory)
            fluxscope.bind(("127.0.0.1", 0))
            fluxscope.settimeout(0.25)
            summary = capture(sim, operator, udp, fluxscope.getsockname()[1], out, 50,
                              clock=lambda: sim.now)
            assert (out / "telemetry.bin").read_bytes() == sim.raw
            frames = [json.loads(line) for line in
                      (out / "telemetry.jsonl").read_text(encoding="utf-8").splitlines()]
            assert summary == json.loads((out / "summary.json").read_text(encoding="utf-8"))
            assert summary["frames_62"] == len(frames)
            if frames:
                packet, address = fluxscope.recvfrom(512)
                assert address[0] == "127.0.0.1"
                assert packet == struct.pack("<62f", *frames[0]["values"]) + TAIL
                assert all(frame["channel_count"] == len(frame["values"]) == 62 for frame in frames)
            return sim, summary, frames

    def test_manual_alignment_with_terminal_at_6_6_seconds(self):
        sim, summary, frames = self.session()
        self.assertEqual(sim.writes, [command_frame(0x18, 0, 50)])
        self.assertEqual(summary["result"], "aligned")
        self.assertEqual(summary["stop"]["offset_rad"], 1.25)
        self.assertGreaterEqual(summary["stop"]["t_s"] - summary["sent_t_s"], 6.6)
        self.assertGreaterEqual(sim.now - summary["stop"]["t_s"], 1.0)
        self.assertGreaterEqual(frames[-1]["t_s"] - summary["stop"]["t_s"], 0.97)

    def test_no_write_without_manual_confirmation_or_valid_baseline(self):
        for options, expected in [
            ({"token": ""}, "cancelled"),
            ({"trigger_at": 0.3}, "precheck_failed"),
            ({"channels": 55}, "precheck_failed"),
        ]:
            with self.subTest(options=options):
                sim, summary, _ = self.session(**options)
                self.assertEqual(sim.writes, [])
                self.assertEqual(summary["result"], expected)

    def test_refusal_and_firmware_rejection(self):
        for options, expected in [
            ({"ack": -2}, "command_rejected"),
            ({"stop": 10}, "alignment_failed"),
            ({"ack": None}, "stop_without_ack"),
        ]:
            with self.subTest(options=options):
                sim, summary, _ = self.session(**options)
                self.assertEqual(len(sim.writes), 1)
                self.assertEqual(summary["result"], expected)

    def test_missing_terminal_and_telemetry_loss_do_not_retry(self):
        for options in ({"terminal_at": 99}, {"silent_after": 0.2}):
            with self.subTest(options=options):
                sim, summary, _ = self.session(**options)
                self.assertEqual(len(sim.writes), 1)
                self.assertEqual(summary["result"], "result_timeout")
                self.assertGreaterEqual(sim.now - summary["sent_t_s"], 8.0)


if __name__ == "__main__":
    unittest.main()
