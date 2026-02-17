# openmanipulatorjmu

Minimal-overhead controller for OpenCR + OpenManipulator-X using dynamixel_sdk.

## Can it control a Dynamixel XM430?

Yes — XM430 actuators speak DYNAMIXEL Protocol 2.0 and share the same core control-table registers used here (Torque Enable, Goal Position, Present Position, etc.). In practice, this library can control:
- an OpenManipulator-X via OpenCR (typically `/dev/ttyACM0`)
- a standalone XM430 via a USB-to-DYNAMIXEL adapter like U2D2 (typically `/dev/ttyUSB0`)

Start with the example:
- `examples/wiggle_xm430.py`

Notes:
- Standalone XM430 setups require external power and the correct TTL/RS-485 wiring.
- If your XM430 is not already in Position Control mode, call `set_operating_mode(3)` (Position) before commanding positions.

## Can I control the arm and an XM430 through the same OpenCR board?

Yes, as long as:
- the XM430 is wired onto the same DYNAMIXEL bus as the arm motors
- it uses Protocol 2.0
- it shares the same baud rate as the bus
- it has a unique ID (does not conflict with the arm IDs)

Example:
- `examples/arm_and_xm430_same_opencr.py`

## Debugging a blinking red LED

On many XM/X-series DYNAMIXELs, a blinking red LED indicates a hardware alarm (voltage/overload/over-temp/etc.).

This repo includes a helper that reads and decodes the motor's Hardware Error Status register:
- `examples/read_hardware_errors.py --ids <id1> <id2> ...`
