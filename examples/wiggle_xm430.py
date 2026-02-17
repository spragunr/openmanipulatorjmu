#!/usr/bin/env python3
"""wiggle_xm430.py

Drive a single Dynamixel XM430 (or similar X-series actuator) using this library.

Hardware notes:
- You need a TTL/RS-485 interface (e.g., U2D2) + external motor power.
- The motor will show up as /dev/ttyUSB* (typically), not /dev/ttyACM*.

Quick start:
- Set ID to your motor's ID (often 1)
- (Optional) set PORT to the adapter port to avoid auto-scan
- Run: python3 examples/wiggle_xm430.py
"""

import time

from openmanipulatorjmu import OPERATING_MODE_POSITION, SimpleOpenManipulatorX


# If you know your port, set it (e.g. "/dev/ttyUSB0"); otherwise leave None.
PORT = None

# If you know your baud, set it (common: 57600 or 1000000); otherwise leave None.
BAUD = None

# Your XM430 ID (set this to match your actuator configuration)
DXL_ID = 1

# Motion endpoints (degrees). For a single discovered joint, pass a 1-element list.
POSE_A = [-45.0]
POSE_B = [45.0]

MOVE_TIME_S = 1.0
PAUSE_S = 0.25


def main() -> int:
    dxl = SimpleOpenManipulatorX(port=PORT, baud=BAUD, ids_hint=[DXL_ID], verbose=True)

    try:
        dxl.connect()

        # Ensure the servo is in Position Control mode.
        # If you intentionally use Extended Position Control, change this to mode=4.
        dxl.set_operating_mode(OPERATING_MODE_POSITION, re_enable=False)

        dxl.enable()

        print("Wiggling XM430 (Ctrl+C to stop)...")
        while True:
            dxl.move_degrees(POSE_A, wait=True, duration_s=MOVE_TIME_S)
            time.sleep(PAUSE_S)

            dxl.move_degrees(POSE_B, wait=True, duration_s=MOVE_TIME_S)
            time.sleep(PAUSE_S)

    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            dxl.disable()
        except Exception:
            pass
        dxl.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
