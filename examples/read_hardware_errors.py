#!/usr/bin/env python3
"""read_hardware_errors.py

Read and print the Hardware Error Status register for one or more Dynamixels.

Examples:
- Use OpenCR (arm):
    python3 examples/read_hardware_errors.py --ids 11 12 13 14 15

- Use an extra XM430 on the same bus (add its ID too):
    python3 examples/read_hardware_errors.py --ids 11 12 13 14 15 1

- Force a specific port/baud:
    python3 examples/read_hardware_errors.py --port /dev/ttyACM0 --baud 1000000 --ids 1
"""

from __future__ import annotations

import argparse

from openmanipulatorjmu import SimpleOpenManipulatorX


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", default=None, type=int)
    ap.add_argument("--ids", nargs="+", type=int, required=True)
    args = ap.parse_args()

    dxl = SimpleOpenManipulatorX(
        port=args.port,
        baud=args.baud,
        ids_hint=args.ids,
        include_all_ids=True,
        verbose=False,
    )

    dxl.connect()
    try:
        errors = dxl.get_hardware_errors(dxl_ids=args.ids)
        for dxl_id in args.ids:
            msgs = errors.get(dxl_id, [])
            if msgs:
                print(f"ID {dxl_id}: ERROR -> {', '.join(msgs)}")
            else:
                status = dxl.read_hardware_error_status(dxl_id)
                print(f"ID {dxl_id}: OK (status=0x{status:02X})")
    finally:
        dxl.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
