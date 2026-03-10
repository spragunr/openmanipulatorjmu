# openmanipulatorjmu

Minimal-overhead controller for OpenCR + OpenManipulator-X using dynamixel_sdk.

Fully AI coded. Use at your own risk.

## Installation

Clone the repository:

```bash
git clone https://github.com/spragunr/openmanipulatorjmu.git
cd openmanipulatorjmu
```

If on the lab machines, you will need to create a Python virtual environment to install some dependencies:

```bash
python3 -m venv venv/
source venv/bin/activate
```

Install package dependencies:

```bash
pip install .

# Or install in editable mode for development:
pip install -e .
```


## Usage

This library provides a simple Python interface for controlling the OpenManipulator-X robot arm.

Example usage:
```python
from openmanipulatorjmu import SimpleOpenManipulatorX
import time

if __name__ == '__main__':

    arm = SimpleOpenManipulatorX()
    try:
        arm.connect()  # auto-connect to the arm (typically /dev/ttyACM0)
        arm.enable()  # enable movement of arm joints

        # A pose can be configured using 5 floats in a sequence.
        pose = [0,-50,30,0,0]
 
        # Move arm to home position.
        arm.move_degrees(pose, duration_s=5.0)
        time.sleep(2.0)

        # Do a little wave.
        pose = [0,-50,60,30,0]
        arm.move_degrees(pose, duration_s=2.0)
        pose = [0,-50,35,10,0]
        arm.move_degrees(pose, duration_s=2.0)
        time.sleep(1.2)

        # Open/Close gripper.
        pose[4] = 80
        arm.move_degrees(pose, duration_s=1.0)
        pose[4] = 15
        arm.move_degrees(pose, duration_s=1.0)

        # arm.disable()  # disables the arms. Watch for falling limbs!

        arm.close()  # closes the port the arm is communicating on; generally good practice

    except Exception as e:
        print('Something went wrong connecting/operating the arm.')
        print('Original error shown below:\n')
        print(e)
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

