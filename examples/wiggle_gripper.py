#!/usr/bin/env python3
"""wiggle_gripper.py

"""

import time

from openmanipulatorjmu import SimpleOpenManipulatorX


# Set PORT to e.g. "/dev/ttyACM0" if you want to force it.
PORT = None
BAUD = None

# Home pose for a 5-joint OpenManipulator-X (j1, j2, j3, j4, gripper)
HOME = [0.0, -45.0, 45.0, 0.0, 0.0]

# Wiggle endpoints
POSE_A = [0.0, -45.0, 45.0, -20.0, 0.0]
POSE_B = [0.0, -45.0, 45.0, 20.0, 0.0]

# How often to send POSE (seconds)
PERIOD_S = 1.0

# Seconds per move command (higher = slower).
MOVE_TIME_S = 1.0


def main() -> int:
    arm = SimpleOpenManipulatorX(port=PORT, baud=BAUD, verbose=True)

    try:
        arm.connect()
        arm.enable()

        print("Moving to home...")
        arm.move_degrees(HOME, wait=True, duration_s=MOVE_TIME_S)

        print("Wiggling gripper (Ctrl+C to stop)...")
        while True:
            arm.move_degrees(POSE_B, wait=True, duration_s=MOVE_TIME_S)
            time.sleep(PERIOD_S)

            arm.move_degrees(POSE_A, wait=True, duration_s=MOVE_TIME_S)
            time.sleep(PERIOD_S)

    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        try:
            arm.disable()
        except Exception:
            pass
        arm.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
