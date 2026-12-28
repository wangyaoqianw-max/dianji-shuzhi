"""Read-only SCPI probe for the Siglent SDS1202X-C.

Usage:
    python probe_scope.py            # list VISA resources only
    python probe_scope.py --query    # also send *IDN? to USB instruments
"""

from __future__ import annotations

import sys

import pyvisa
from pyvisa.errors import VisaIOError


def main() -> int:
    want_query = "--query" in sys.argv[1:]
    rm = pyvisa.ResourceManager()
    print(f"PyVISA: {pyvisa.__version__}")
    print(f"VISA library: {rm.visalib}")
    try:
        resources = list(rm.list_resources("?*"))
        print(f"VISA resources ({len(resources)}):")
        for resource in resources:
            print(f"  {resource}")

        usb_resources = [
            r for r in resources
            if r.upper().startswith("USB") and r.upper().endswith("::INSTR")
        ]
        if want_query and not usb_resources:
            print("No USB instrument resource found.")
            return 2

        for resource in usb_resources if want_query else []:
            print(f"Opening {resource} ...")
            try:
                with rm.open_resource(resource) as scope:
                    scope.timeout = 5000  # milliseconds
                    scope.write_termination = "\n"
                    scope.read_termination = "\n"
                    response = scope.query("*IDN?")
                print(f"*IDN? -> {response!r}")
            except VisaIOError as exc:
                print(f"VISA I/O error for {resource}: {exc}")
                return 1
        return 0
    finally:
        rm.close()


if __name__ == "__main__":
    raise SystemExit(main())
