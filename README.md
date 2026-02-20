# openmanipulatorjmu

Minimal-overhead controller for OpenCR + OpenManipulator-X using dynamixel_sdk.

Fully AI coded. Use at your own risk.

## Installation

Clone the repository and install it using pip:

```bash
git clone https://github.com/spragunr/openmanipulatorjmu.git
cd openmanipulatorjmu
pip install .
```

Or install in editable mode for development:

```bash
pip install -e .
```


## Usage

This library provides a simple Python interface for controlling the OpenManipulator-X robot arm.

Example usage:
```python
from openmanipulatorjmu import SimpleOpenManipulatorX
import time

# Auto-connect to the arm
arm = SimpleOpenManipulatorX()
if arm.connect():
    # Move joints to home position
    arm.go_home(2.0)
    time.sleep(2.0)

    # Open gripper
    arm.open_gripper(1.0)
    time.sleep(1.0)
    
    # Close gripper
    arm.close_gripper(1.0)
    time.sleep(1.0)

    arm.close()
```

See the `examples/` directory for complete scripts.

## Extra Features

### Additional Dynamixel Support

This library can also control standalone XM430 actuators or handle setups where an extra XM430 is added to the same bus as the arm (e.g., a 5th DoF or a mobile base wheel).

See `examples/wiggle_xm430.py` for standalone usage, or `examples/arm_and_xm430_same_opencr.py` for mixed usage.

### Debugging Hardware Errors

If you see a blinking red LED on your motors (indicating a hardware alarm), you can read the error status programmatically:

```python
# Check for errors on all connected joints
errors = arm.get_hardware_errors()
for motor_id, error_list in errors.items():
    if error_list:
        print(f"Motor {motor_id} errors: {error_list}")
```

