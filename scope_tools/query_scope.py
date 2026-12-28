"""Read-only SCPI queries for the Siglent SDS1202X-C.

Only SCPI queries (a "?" command header, optionally followed by a parameter)
are sent. Every raw response is saved to a timestamped JSON log under query_logs/.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime
from pathlib import Path

import pyvisa
from pyvisa.errors import VisaIOError


# Command syntax follows the Siglent Digital Oscilloscopes Programming Guide
# (EN02E), applicable to the SDS1000X-E/X-C SPO models.
SETTINGS_QUERIES = [
    "*IDN?",
    "C1:VDIV?",
    "C1:OFST?",
    "C1:ATTN?",
    "C1:CPL?",
    "C1:TRA?",
    "C2:VDIV?",
    "C2:OFST?",
    "C2:ATTN?",
    "C2:CPL?",
    "C2:TRA?",
    "TDIV?",
    "TRDL?",
    "SAST?",
    "TRMD?",
    "TRSE?",
    "C1:TRLV?",
    "C1:TRSL?",
    "C1:TRCP?",
    "C2:TRLV?",
    "C2:TRSL?",
    "C2:TRCP?",
    "SARA?",
]

MEASURE_QUERIES = [
    "SAST?",
    "C1:PAVA? PKPK",
    "C1:PAVA? MAX",
    "C1:PAVA? MIN",
    "C1:PAVA? AMPL",
    "C1:PAVA? FREQ",
    "C1:PAVA? PER",
    "C1:PAVA? DUTY",
    "C1:PAVA? RISE",
]

# Note: on this unit (SDS1202X-C, firmware 1.3.28), querying C2:PAVA? while
# CH2 was OFF turned CH2 ON and changed the sample rate from 1 GSa/s to
# 500 MSa/s. The original state was restored with C2:TRA OFF. Do not query
# CH2 measurements here unless CH2 is already on and that behavior is intended.

LOG_DIR = Path(__file__).resolve().parent / "query_logs"


def find_scope(rm: pyvisa.ResourceManager) -> str:
    usb_resources = [
        str(r) for r in rm.list_resources("USB?*::INSTR")
    ]
    if len(usb_resources) != 1:
        raise RuntimeError(
            "Expected exactly one USB instrument resource, found: "
            + repr(usb_resources)
        )
    return usb_resources[0]


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--group",
        choices=("settings", "measure", "all"),
        default="all",
        help="which predefined read-only query group to run",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=15.0,
        help="per-query timeout in seconds",
    )
    args = parser.parse_args()

    queries: list[str] = []
    if args.group in ("settings", "all"):
        queries.extend(SETTINGS_QUERIES)
    if args.group == "all":
        queries.append("SAST?")
    if args.group in ("measure", "all"):
        queries.extend(MEASURE_QUERIES)

    # Guard: this tool is read-only by design. Query headers end with "?"
    # (some measurement queries carry a parameter after the header).
    assert all(q.strip().split(maxsplit=1)[0].endswith("?") for q in queries)

    rm = pyvisa.ResourceManager()
    records: list[dict[str, object]] = []
    scope_resource = ""
    try:
        scope_resource = find_scope(rm)
        print(f"Resource: {scope_resource}")
        with rm.open_resource(scope_resource) as scope:
            scope.timeout = int(args.timeout * 1000)
            scope.write_termination = "\n"
            scope.read_termination = "\n"
            for index, query in enumerate(queries):
                started = time.perf_counter()
                record: dict[str, object] = {"query": query}
                try:
                    response = scope.query(query)
                    record["response"] = response
                    elapsed = time.perf_counter() - started
                    record["elapsed_s"] = round(elapsed, 3)
                    print(f"[{index:02d}] {query} -> {response}")
                except VisaIOError as exc:
                    elapsed = time.perf_counter() - started
                    record["error"] = f"{type(exc).__name__}: {exc}"
                    record["elapsed_s"] = round(elapsed, 3)
                    print(f"[{index:02d}] {query} -> ERROR: {exc}")
                    try:
                        scope.clear()
                    except Exception as clear_exc:  # noqa: BLE001
                        record["clear_error"] = repr(clear_exc)
                records.append(record)
    finally:
        rm.close()

    LOG_DIR.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = LOG_DIR / f"query_{args.group}_{stamp}.json"
    log_path.write_text(
        json.dumps(
            {
                "timestamp": datetime.now().isoformat(timespec="seconds"),
                "resource": scope_resource,
                "group": args.group,
                "records": records,
            },
            ensure_ascii=False,
            indent=2,
        )
        + "\n",
        encoding="utf-8",
    )
    print(f"Log saved: {log_path}")
    return 1 if any("error" in r for r in records) else 0


if __name__ == "__main__":
    raise SystemExit(main())
