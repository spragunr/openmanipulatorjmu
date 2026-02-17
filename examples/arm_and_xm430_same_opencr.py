#!/usr/bin/env python3
"""arm_and_xm430_same_opencr.py

Single script controlling BOTH:
- OpenManipulator-X (via OpenCR on /dev/ttyACM*)
- An extra Dynamixel XM430 on the SAME Dynamixel bus (same OpenCR board)

Assumptions:
- All motors are on the same TTL bus and powered appropriately.
- The XM430 uses Protocol 2.0 and is set to the SAME baud rate as the arm bus.
- The XM430 has a unique ID that does not conflict with the arm (arm commonly uses 11-15).

Tip: If the XM430 isn't in Position Control mode, this script will set it.
"""

import time

from openmanipulatorjmu import OPERATING_MODE_POSITION, SimpleOpenManipulatorX


# OpenCR serial port is usually /dev/ttyACM0; leave None to auto-scan.
PORT = None

# OpenManipulator-X bus is commonly 1,000,000 baud; leave None to auto-try.
BAUD = None

# Arm motor IDs (common default for OpenManipulator-X)
ARM_IDS = [11, 12, 13, 14, 15]

# Extra XM430 ID on the same bus
XM_ID = 1

# Arm home pose in degrees (j1, j2, j3, j4, gripper)
ARM_HOME = [0.0, -45.0, 45.0, 0.0, 0.0]

# XM wiggle endpoints in degrees
XM_A = -45.0
XM_B = 45.0

MOVE_TIME_S = 1.0
PAUSE_S = 0.25


def main() -> int:
    # One controller instance, one serial port, multiple IDs.
    dxl = SimpleOpenManipulatorX(
        port=PORT,
        baud=BAUD,
        ids_hint=[*ARM_IDS, XM_ID],
        include_all_ids=True,
        verbose=True,
    )

    try:
        dxl.connect()

        # Poll hardware error status while running so a blinking red LED gets decoded
        # immediately in the same script.
        dxl.start_error_monitor(
            poll_s=0.05,
            print_on_change=True,
            print_initial_ok=False,
            log_comm_failures=True,
            disable_on_error=False,
        )

        # Set the XM430 operating mode (arm motors are typically already correct).
        dxl.set_operating_mode(
            OPERATING_MODE_POSITION, dxl_ids=[XM_ID], re_enable=False
        )

        dxl.enable()

        # Move just the arm to home (leave XM where it is).
        dxl.command_degrees_by_id(
            {dxl_id: deg for dxl_id, deg in zip(ARM_IDS, ARM_HOME)},
            wait=True,
            duration_s=MOVE_TIME_S,
        )

        print("Wiggling XM430 while holding arm (Ctrl+C to stop)...")
        while True:
            dxl.command_degrees_by_id({XM_ID: XM_A}, wait=True, duration_s=MOVE_TIME_S)
            time.sleep(PAUSE_S)
            dxl.command_degrees_by_id({XM_ID: XM_B}, wait=True, duration_s=MOVE_TIME_S)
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
