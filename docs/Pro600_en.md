# myCobot Pro 600 Python API (ElephantRobot)

Use this client with the controller's text-based TCP service. Import it with `from pymycobot import ElephantRobot`.

This guide covers public methods documented for the Pro 600 and client functions built on those commands. Start the TCP service on the robot before connecting.

## Connect and read joint angles

`ElephantRobot(host, port, debug=False)` creates a client. Supply the robot IP or hostname and the server port (5001 in the example). Set `debug=True` to log traffic. NumPy is required. Replace the example address with your own. This example reads state without enabling or moving the arm.

- **Parameters:**
  - `host` (`str`): Robot IP address or hostname.
  - `port` (`int`): TCP server port, e.g. 5001.
  - `debug` (`bool`): Enable communication logs, default `False`.

```python
from pymycobot import ElephantRobot

robot = ElephantRobot("192.168.137.182", 5001)
if not robot.start_client():
    raise ConnectionError("Cannot connect to the robot")
try:
    angles = robot.get_angles()
    if angles == [-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]:
        raise RuntimeError("Invalid joint angles")
    print(angles)
finally:
    robot.stop_client()
```

Call the methods below on `robot`. Return values refer to Python results. `None` gives no confirmation of execution. A receive timeout (10 seconds) or malformed response can produce an empty text result. Connection, send and parsing errors can still raise exceptions.

## Python API reference

### 1. Connection and status

#### `get_ip()`

- **Function:** Read the configured endpoint.
- **Return value:** `(host, port)` tuple.

#### `set_ip(host, port)`

- **Function:** Set the address and port of the robot Socket server.
- **Parameters:**
  - `host` (`str`): Robot IP address or hostname.
  - `port` (`int`): TCP server port, e.g. 5001.
- **Return value:**
  - `True`: Success.
  - `False`: Failure.
- **Note:** The address and port cannot be changed while connected.

#### `start_client()`

- **Function:** Connect to the TCP server.
- **Return value:**
  - `True`: Success.
  - `False`: Failure.

#### `stop_client()`

- **Function:** Close the socket. Create a new instance to reconnect.
- **Return value:** `None`.

#### `state_check()`

- **Function:** Check whether motion is enabled.
- **Return value:** `bool`, missing replies can also yield `False`.

#### `check_running()`

- **Function:** Check whether the robot is moving.
- **Return value:** `bool`, missing replies can also yield `False`.

#### `read_next_error()`

- **Function:** Read the next error. An empty string can also mean the queue is empty.
- **Return value:** `str` reply payload, `""` on timeout.

#### `clear_all_errors()`

- **Function:** Drain errors until an empty reply, including a timeout.
- **Return value:** `None`.

### 2. Joint and Cartesian motion

Angles are in degrees. Poses use `[x, y, z, rx, ry, rz]` in millimetres and degrees. Group moves and jogs use speeds from 0 to 2000. Jog directions are `-1` negative, `0` stop and `1` positive. Axis names are `X/Y/Z/RX/RY/RZ`.

```python
from pymycobot.elephantrobot import JogMode
```

#### `get_angles()`

- **Function:** Read J1–J6 angles in degrees.
- **Return value:** List of six floats. On parse failure, returns `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`.
- **Note:** Never use the failure value as a motion target.

#### `write_angles(angles, speed)`

- **Function:** Send six joint angles and a speed.
- **Parameters:**
  - `angles` (`list[float]`): Six angles in degrees ordered J1–J6.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.
- **Joint limits (degrees):** J1 [−180, 180], J2 [−270, 90], J3 [−150, 150], J4 [−260, 80], J5 [−168, 168], J6 [−174, 174].

#### `write_angle(joint, value, speed)`

- **Function:** Read all angles and replace index 0–5. Skip the write on an invalid reading.
- **Parameters:**
  - `joint` (`int`): Joint index 0–5 for J1–J6.
  - `value` (`float`): Target joint angle in degrees.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.
- **Note:** See `write_angles()` for joint limits. Index `0` selects J1.

#### `get_coords()`

- **Function:** Read the flange pose.
- **Return value:** List of six floats. On parse failure, returns `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`.
- **Note:** Never use the failure value as a motion target.

#### `write_coords(coords, speed)`

- **Function:** Send a six-component target pose and speed.
- **Parameters:**
  - `coords` (`list[float]`): Six pose components [x, y, z, rx, ry, rz] in mm and degrees.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.

#### `write_coord(axis, value, speed)`

- **Function:** Read the pose and replace index 0–5. Skip the write on an invalid reading.
- **Parameters:**
  - `axis` (`int`): Index 0–5 for X, Y, Z, RX, RY, RZ.
  - `value` (`float`): Target axis value in mm or degrees.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.

#### `is_in_position(coords, jog_mode)`

- **Function:** Compare current joint angles or pose with the target.
- **Parameters:**
  - `coords` (`list[float]`): Six joint angles (degrees) or a pose (mm, degrees) matching jog_mode.
  - `jog_mode` (`JogMode`): JogMode.JOG_JOINT compares angles, JogMode.JOG_TELEOP compares poses.
- **Return value:** `True` if the target matches, otherwise `False`. An invalid mode type raises `TypeError`.
- **Note:** This compares a single reading locally without waiting for motion to finish. Pass a `JogMode` member, not its integer value.

#### `jog_angle(joint_str, direction, speed)`

- **Function:** Jog a joint using a J1–J6 string.
- **Parameters:**
  - `joint_str` (`str`): Joint name J1–J6.
  - `direction` (`int`): -1 negative, 0 stop, 1 positive.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.

#### `jog_coord(axis_str, direction, speed)`

- **Function:** Jog a Cartesian axis by name.
- **Parameters:**
  - `axis_str` (`str`): Axis name X, Y, Z, RX, RY or RZ.
  - `direction` (`int`): -1 negative, 0 stop, 1 positive.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.

#### `task_stop()`

- **Function:** Request a task stop.
- **Return value:** `None`.

#### `command_wait_done()`

- **Function:** Wait for the command completion reply. A timeout also ends the wait.
- **Return value:** `None`.

#### `wait(seconds)`

- **Function:** Request a controller delay in seconds.
- **Parameters:**
  - `seconds` (`int`): Time to wait in seconds.
- **Return value:** `None`.

### 3. Speed and load

#### `get_speed()`

- **Function:** Read the current speed.
- **Return value:** `float`, conversion failure `-9999.99`.

#### `set_speed(percentage)`

- **Function:** Set speed as a percentage from 0 to 100.
- **Parameters:**
  - `percentage` (`int`): Speed percentage 0–100.
- **Return value:** `None`.

#### `send_feed_override(override)`

- **Function:** Set feed override from 0 to 100 via set_feed_rate.
- **Parameters:**
  - `override` (`int`): Feed override percentage 0–100.
- **Return value:** `int`, success `0`, conversion failure `-9999`.

#### `get_acceleration()`

- **Function:** Read acceleration.
- **Return value:** `int`, conversion failure `-9999`.

#### `set_acceleration(acceleration)`

- **Function:** Set integer acceleration.
- **Parameters:**
  - `acceleration` (`int`): Acceleration setting.
- **Return value:** `None`.

#### `set_payload(payload)`

- **Function:** Set the payload parameter from 0.0 to 2.0 kg.
- **Parameters:**
  - `payload` (`float`): Payload setting 0.0–2.0 kg.
- **Return value:** `None`.

#### `set_carte_torque_limit(axis_str, value)`

- **Function:** Set the torque limit for the named Cartesian axis.
- **Parameters:**
  - `axis_str` (`str`): Axis name X, Y, Z, RX, RY or RZ.
  - `value` (`float`): Torque limit for the selected axis.
- **Return value:** `None`.

#### `set_upside_down(up_down)`

- **Function:** Set the mounting orientation of the arm.
- **Parameters:**
  - `up_down` (`bool`): True sends 0, False sends 1.
- **Return value:** `None`.
- **Note:** The client sends `0` for `True` and `1` for `False`. Based on the GitBook Socket definitions, this reverses the Python docstring mapping. Verify the controller version and physical mounting before changing this setting.

### 4. Tool coordinates

Pass six-element NumPy arrays. This example updates only the local transform. Zero offset aligns the tool and flange frames.

```python
import numpy as np

robot.tool_matrix = robot.set_tool_reference(np.zeros(6))
```

#### `set_tool_reference(tool_reference)`

- **Function:** Compute the transform from the tool offset.
- **Parameters:**
  - `tool_reference` (`numpy.ndarray`): Tool offset [x, y, z, rx, ry, rz] in mm and degrees.
- **Return value:** 4×4 `numpy.ndarray`.
- **Note:** This method leaves `tool_matrix` unchanged. Assign the returned matrix as shown above.

#### `get_tool_coords()`

- **Function:** Transform the flange pose using the stored matrix. Check flange data first.
- **Return value:** Six-element `numpy.ndarray`.

#### `write_tool_coords(tool_coords, speed)`

- **Function:** Convert a tool target to a flange pose and send it.
- **Parameters:**
  - `tool_coords` (`numpy.ndarray`): Target tool pose [x, y, z, rx, ry, rz] in mm and degrees.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.

### 5. Inputs and outputs

Check the controller pin mapping. The GitBook examples use 0–5 for base IO, 16 for tool input and 16–17 for tool outputs.

#### `get_digital_in(pin_number)`

- **Function:** Read a digital input pin.
- **Parameters:**
  - `pin_number` (`int`): Base inputs 0–5 or tool input 16.
- **Return value:** `0` low, `1` high, conversion failure `-9999`.

#### `get_digital_out(pin_number)`

- **Function:** Read a digital output pin.
- **Parameters:**
  - `pin_number` (`int`): Base outputs 0–5 or tool outputs 16 and 17.
- **Return value:** `0` low, `1` high, conversion failure `-9999`.

#### `set_digital_out(pin_number, pin_signal)`

- **Function:** Drive an output low (0) or high (1).
- **Parameters:**
  - `pin_number` (`int`): Base outputs 0–5 or tool outputs 16 and 17.
  - `pin_signal` (`int`): 0 low, 1 high.
- **Return value:** `None`.

### 6. Programs and variables

#### `program_open(file_path)`

- **Function:** Open a program on the controller.
- **Parameters:**
  - `file_path` (`str`): Program path on the controller.
- **Return value:** `int`, success `0`, conversion failure `-9999`.

#### `program_run(start_line)`

- **Function:** Run from a line number. Use 0 for the beginning.
- **Parameters:**
  - `start_line` (`int`): Starting line, 0 for the beginning.
- **Return value:** `int`, success `0`, conversion failure `-9999`.
- **Note:** Check that `program_open()` returned `0` first. Successful startup does not confirm that the program has finished.

#### `assign_variable(var_name, var_value)`

- **Function:** Set a program variable. Include double quotes around string values.
- **Parameters:**
  - `var_name` (`str`): Program variable name.
  - `var_value` (`str`): Text representation of the value, including double quotes for strings.
- **Return value:** `None`.

#### `get_variable(var_name)`

- **Function:** Read a variable by name as text.
- **Parameters:**
  - `var_name` (`str`): Program variable name.
- **Return value:** `str` reply payload, `""` on timeout.

References: [Pro 600 Python guide (Chinese)](https://docs.elephantrobotics.com/docs/pro600-cn/2-serialproduct/2.3-myCobot_Pro_600/2.3.6-PythonSecondaryDevelopment.html) · [Pro 600 Socket API (Chinese)](https://docs.elephantrobotics.com/docs/pro600-cn/2-serialproduct/2.3-myCobot_Pro_600/2.3.5-Socket%20API%20InterfaceDescription.html)
