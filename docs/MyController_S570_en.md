# myController S570 Python API

## Preparing for Use

- Use a version of `pymycobot` that includes `Exoskeleton` and `ExoskeletonSocket`.
- For a serial connection, use the actual port name. The baud rate is 1,000,000.
- For Wi-Fi, the computer must be able to reach the S570. The default IP address is `192.168.4.1` and the TCP port is `80`.

## API Usage Instructions

### 1. Connecting to the Device

Choose either serial or Wi-Fi. Both connection types share the same data and configuration methods.

```python
from pymycobot import Exoskeleton, ExoskeletonSocket

# Serial connection. Replace COM5 with the actual port name.
s570 = Exoskeleton(port="COM5", timeout=1.0, debug=False)

# Wi-Fi connection. Use this line in place of the serial connection above.
# s570 = ExoskeletonSocket(ip="192.168.4.1", port=80, timeout=1.0, debug=False)

print(s570.get_all_data())
```

#### `Exoskeleton(port, timeout=1.0, debug=False)`

- **Function** Create the connection and open the S570 serial port automatically.
- **Parameters**
  - `port` is the serial port name or device path, such as `COM5`.
  - `timeout` is the read timeout in seconds. The default is `1.0`.
  - `debug` controls debug logging. The default is `False`.
- **Return value** A serial connection object.

#### `ExoskeletonSocket(ip="192.168.4.1", port=80, timeout=1.0, debug=False)`

- **Function** Create the connection and connect to the S570 over Wi-Fi automatically.
- **Parameters**
  - `ip` is the S570 IP address. The default is `192.168.4.1`.
  - `port` is the TCP port. The default is `80`.
  - `timeout` is the read timeout in seconds. The default is `1.0`.
  - `debug` controls debug logging. The default is `False`.
- **Return value** A Wi-Fi connection object.

### 2. Arm and Joint Data

#### `get_all_data()`

- **Function** Read data from both arms.
- **Return value** Two lists in left-arm, right-arm order. Each list contains J1 through J7 angles in degrees, followed by the Atom button, joystick button, button 1, button 2, and joystick X and Y values. Firmware that reports end-effector coordinates appends `x, y, z, rx, ry, rz` to each list.

#### `get_arm_data(arm)`

- **Function** Read data from one arm.
- **Parameter** `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
- **Return value** One arm data list, with fields in the same order as the individual arm lists returned by `get_all_data()`.

#### `get_joint_data(arm, id)`

- **Function** Read the angle of one joint on the selected arm.
- **Parameters**
  - `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
  - `id` is the joint identifier, an integer from `1` to `7`.
- **Return value** The joint angle in degrees.

#### `set_zero(arm, id)`

- **Function** Set the current position of the selected joint as its zero position.
- **Parameters**
  - `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
  - `id` is the joint identifier, an integer from `1` to `7`.
- **Return value** The integer `1` on success or `None` on a read timeout or invalid reply.

### 3. Atom Display

#### `set_color(arm, red, green, blue)`

- **Function** Set the RGB color of the selected Atom.
- **Parameters**
  - `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
  - `red`, `green`, and `blue` are the channel values, each an integer from `0` to `255`.
- **Return value** The integer `1` on success or `None` on a read timeout or invalid reply.

#### `set_atom_matrix(arm)`

- **Function** Set the matrix display on the selected Atom.
- **Parameter** `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
- **Return value** The integer `1` on success or `None` on a read timeout or invalid reply.

### 4. Firmware Versions

#### `get_basic_version()`

- **Function** Read the Basic firmware major and minor version.
- **Return value** A float, such as `1.1`.

#### `get_basic_patch_version()`

- **Function** Read the Basic firmware patch version.
- **Return value** An integer. For firmware version `1.1.0`, the patch value is `0`. Returns `None` if older firmware omits the field.

#### `get_atom_version(arm)`

- **Function** Read the major and minor version of the selected Atom firmware.
- **Parameter** `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
- **Return value** A float, such as `1.1`.

#### `get_atom_patch_version(arm)`

- **Function** Read the patch version of the selected Atom firmware.
- **Parameter** `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
- **Return value** An integer. Returns `None` if older firmware omits the field.

#### `get_joint_firmware_version(arm, joint_id)`

- **Internal API** For internal use only.
- **Function** Read the GD32 firmware version of the selected joint.
- **Parameters**
  - `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
  - `joint_id` is the joint identifier, an integer from `1` to `7`.
- **Return value** A version string on success, such as `"3.10"`. Returns the integer `-1` on a read timeout, an invalid response, or the `00 00` firmware failure placeholder.

### 5. Magnetic Diagnostics

#### `set_magnetic_diagnostic_enabled(arm, enabled)`

- **Internal API** For internal use only.
- **Function** Set the magnetic diagnostic switch for all seven joints on the selected arm.
- **Parameters**
  - `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
  - `enabled` is the switch value. Use integer `0` to disable diagnostics or `1` to enable them.
- **Return value** Returns `1` when diagnostics are successfully enabled, `0` when they are successfully disabled, or `None` on a read timeout or invalid response.

#### `get_magnetic_diagnostic_enabled(arm)`

- **Internal API** For internal use only.
- **Function** Read the magnetic diagnostic switches for the selected arm.
- **Parameter** `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
- **Return value** Seven switch values in J1 through J7 order. A value of `0` may also indicate that the firmware could not read the switch for that joint.

#### `get_magnetic_diagnostic_data(arm, output=False)`

- **Internal API** For internal use only.
- **Prerequisite** Call `set_magnetic_diagnostic_enabled(arm, 1)` to enable diagnostics for that arm before reading. The setting is lost when power is removed. Enable diagnostics again after a power cycle or restart.
- **Function** Read magnetic diagnostic data for the selected arm.
- **Parameters**
  - `arm` is the arm identifier. Use integer `1` for the left arm or `2` for the right arm.
  - `output` is a boolean and defaults to `False`. Pass `True` to print a Chinese message for each joint with magnet detection, magnetic field flags, AGC, and magnitude. An all-zero reading is reported as no valid diagnostic data.
- **Exception** A non-boolean `output` value, including `None`, an integer, or `print`, raises `ExoskeletonDataException` before the SDK sends the command.
- **Return value** Seven `(status, agc, magnitude)` tuples in J1 through J7 order. A joint reports `(0, 0, 0)` if diagnostics are disabled or the read fails.
  - The first tuple item, `status`, is the status byte and contains three flags.
    - `MD` is bit 5. A value of `1` means a magnet was detected.
    - `ML` is bit 4. A value of `1` means the firmware flagged a weak magnetic field.
    - `MH` is bit 3. A value of `1` means the firmware flagged a strong magnetic field.
  - `agc` is the automatic gain control reading.
  - `magnitude` is the unsigned magnetic magnitude formed from the high and low bytes.
- **Return example** If a joint returns `(51, 128, 737)`, its `status` is `51` (`0x33`). Bits 5 and 4 are both set, indicating that a magnet was detected and the firmware flagged a weak magnetic field. The third value, `737`, is the magnetic magnitude.
- **Output example** `data = s570.get_magnetic_diagnostic_data(2, True)` prints Chinese messages and still assigns the original return value to `data`.
- **Normal reference values** `MD=1` and `ML=MH=0`, with AGC approximately `21` to `23`. Newer magnets typically report a magnitude of approximately `2050` to `2100`.
- **Older magnet readings** The magnitude is typically below `2000`.

### 6. Return Values, Exceptions, and Debug Logging

- **Return value** On a read timeout or invalid response, `get_joint_firmware_version()` returns `-1` and the other device methods return `None`. Use `result is None` when checking for a missing patch version or diagnostic switch value, since `0` is valid.
- **Exception** The SDK raises `ExoskeletonDataException` when it rejects an invalid parameter. This exception inherits from `ValueError`. Its message includes the class name, parameter name, allowed values, and received value.
- **Debug logging** Pass `debug=True` when creating the connection to log hexadecimal request and response frames, read timeouts, and invalid frame reasons. The default format displays the full `DEBUG` level name. The logger names are `pymycobot.exoskeleton` for serial and `pymycobot.exoskeletonsocket` for Wi-Fi. If the application already has logging handlers, the SDK uses the existing configuration.
