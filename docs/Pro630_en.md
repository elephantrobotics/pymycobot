# myCobot Pro 630 Python API (ElephantRobot)

Use this client with the controller's text-based TCP service. Import it with `from pymycobot import ElephantRobot`.

## Connect and read joint angles

`ElephantRobot(host, port, debug=False)` creates a client. Supply the robot IP or hostname and the server port (5001 in the example). Set `debug=True` to log traffic. NumPy is required. Replace the example address with your own. This example reads state without enabling or moving the arm.

- **Parameters:**
  - `host` (`str`): Robot IP address or hostname.
  - `port` (`int`): TCP server port, e.g. 5001.
  - `debug` (`bool`): Enable communication logs, default `False`.

```python
from pymycobot import ElephantRobot

robot = ElephantRobot("192.168.10.158", 5001)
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

Call the methods below on `robot`. The tables describe Python results. `None` gives no confirmation of execution. A receive timeout (10 seconds) or malformed response can produce an empty text result. Connection, send and parsing errors can still raise exceptions.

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

#### `detect_robot()`

- **Function:** Read the model code.
- **Return value:** `int`, conversion failure `-9999`.

#### `start_robot()`

- **Function:** Request startup and enable. Verify with state_check().
- **Return value:** Always `True` on normal return, reply unchecked.

#### `recover_robot()`

- **Function:** Request startup again after resolving the collision.
- **Return value:** Always `True` on normal return, reply unchecked.

#### `is_power_on()`

- **Function:** Check power.
- **Return value:** `bool`, missing replies can also yield `False`.

#### `state_check()`

- **Function:** Check whether motion is enabled.
- **Return value:** `bool`, missing replies can also yield `False`.

#### `check_running()`

- **Function:** Check whether the robot is moving.
- **Return value:** `bool`, missing replies can also yield `False`.

#### `is_collision_detected()`

- **Function:** Check the collision input.
- **Return value:** `bool`, missing replies can also yield `False`.

#### `get_robot_state()`

- **Function:** Read status bits from the left. Bit 0 indicates power and bit 11 indicates motion enable.
- **Return value:** `str` of 64 binary digits, `""` on timeout.

#### `read_next_error()`

- **Function:** Read the next error. An empty string can also mean the queue is empty.
- **Return value:** `str` reply payload, `""` on timeout.

#### `clear_all_errors()`

- **Function:** Drain errors until an empty reply, including a timeout.
- **Return value:** `None`.

#### `get_joint_loss_pkg(joint_number)`

- **Function:** Read packet loss for a Joint enum member.
- **Parameters:**
  - `joint_number` (`Joint`): Joint.J1 through Joint.J6.
- **Return value:** `int`, conversion failure `-9999`.


### 2. Joint and Cartesian motion

Angles are in degrees. Poses use `[x, y, z, rx, ry, rz]` in millimetres and degrees. Group moves and jogs use speeds from 0 to 2000. Jog directions are `-1` negative, `0` stop and `1` positive. Axis names are `X/Y/Z/RX/RY/RZ`.

```python
from pymycobot.pro630common import Joint, Axis
from pymycobot.elephantrobot import JogMode
```

#### `get_angles()`

- **Function:** Read J1–J6 angles in degrees.
- **Return value:** List of six floats. On parse failure, returns `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`.
- **Note:** Never use the failure value as a motion target.

#### `get_angle(joint)`

- **Function:** Read one joint angle in degrees, e.g. Joint.J1.
- **Parameters:**
  - `joint` (`Joint`): Joint.J1 through Joint.J6.
- **Return value:** `float`, conversion failure `-9999.99`.

#### `write_angles(angles, speed)`

- **Function:** Send six joint angles and a speed.
- **Parameters:**
  - `angles` (`list[float]`): Six angles in degrees ordered J1–J6.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.

#### `write_angle(joint, value, speed)`

- **Function:** Read all angles and replace index 0–5. Skip the write on an invalid reading.
- **Parameters:**
  - `joint` (`int`): Joint index 0–5 for J1–J6.
  - `value` (`float`): Target joint angle in degrees.
  - `speed` (`int`): Motion speed 0–2000.
- **Return value:** `None`.

#### `get_coords()`

- **Function:** Read the flange pose.
- **Return value:** List of six floats. On parse failure, returns `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`.
- **Note:** Never use the failure value as a motion target.

#### `get_coord(axis)`

- **Function:** Read one component, e.g. Axis.X.
- **Parameters:**
  - `axis` (`Axis`): One of Axis.X, Axis.Y, Axis.Z, Axis.RX, Axis.RY or Axis.RZ.
- **Return value:** `float`, conversion failure `-9999.99`.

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

#### `jog_relative(joint_id, angle, speed, mode)`

- **Function:** Move a joint or Cartesian axis by a signed increment.
- **Parameters:**
  - `joint_id` (`str`): Joint J1–J6 or axis X, Y, Z, RX, RY, RZ.
  - `angle` (`float`): Signed increment in mm for translation or degrees for rotation.
  - `speed` (`int`): Motion speed 0–2000.
  - `mode` (`int`): 0 Cartesian, 1 joint.
- **Return value:** `str` reply payload, `""` on timeout.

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

#### `set_free_move_mode(on=True)`

- **Function:** Enable or disable free movement.
- **Parameters:**
  - `on` (`bool`): True enables free movement, False disables it, default `True`.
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

- **Function:** Set the payload parameter from 0.0 to 2.0.
- **Parameters:**
  - `payload` (`float`): Payload setting 0.0–2.0.
- **Return value:** `None`.

#### `get_payload()`

- **Function:** Read the payload setting.
- **Return value:** `float`, conversion failure `-9999.99`.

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
  - `pin_number` (`int`): Pin number 0–63, physical mapping depends on the controller.
- **Return value:** `0` low, `1` high, conversion failure `-9999`.

#### `get_digital_out(pin_number)`

- **Function:** Read a digital output pin.
- **Parameters:**
  - `pin_number` (`int`): Pin number 0–63, physical mapping depends on the controller.
- **Return value:** `0` low, `1` high, conversion failure `-9999`.

#### `set_digital_out(pin_number, pin_signal)`

- **Function:** Drive an output low (0) or high (1).
- **Parameters:**
  - `pin_number` (`int`): Pin number 0–63, physical mapping depends on the controller.
  - `pin_signal` (`int`): 0 low, 1 high.
- **Return value:** `None`.

#### `get_analog_in(pin_number)`

- **Function:** Read an analog input channel.
- **Parameters:**
  - `pin_number` (`int`): Pin number 0–63, physical mapping depends on the controller.
- **Return value:** `float`, conversion failure `-9999.99`.

#### `get_analog_out(pin_number)`

- **Function:** Read an analog output channel.
- **Parameters:**
  - `pin_number` (`int`): Pin number 0–63, physical mapping depends on the controller.
- **Return value:** `float`, conversion failure `-9999.99`.

#### `set_analog_out(pin_number, pin_value)`

- **Function:** Write an analog output. Channel and value are converted to integers.
- **Parameters:**
  - `pin_number` (`int`): Pin number 0–63, physical mapping depends on the controller.
  - `pin_value` (`float`): Analog output value, converted to an integer before transmission.
- **Return value:** `None`.

#### `get_joint_current(joint_number)`

- **Function:** Read joint current by index 0–5.
- **Parameters:**
  - `joint_number` (`int`): Joint index 0–5 for J1–J6.
- **Return value:** `float`, conversion failure `-9999.99`.


### 6. Files and programs

#### `upload_file(local_filename, remote_filename)`

- **Function:** Upload a local file to the remote path.
- **Parameters:**
  - `local_filename` (`str`): Local source file path.
  - `remote_filename` (`str`): File path on the controller.
- **Return value:** `str` reply payload, `""` on timeout.

#### `read_text_file(remote_filename)`

- **Function:** Read a remote text file.
- **Parameters:**
  - `remote_filename` (`str`): File path on the controller.
- **Return value:** `str` reply payload, `""` on timeout.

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


### 7. Grippers and electric grippers

#### `set_gripper_mode(mode)`

- **Function:** Select the gripper communication mode.
- **Parameters:**
  - `mode` (`int`): 0 for RS-485, 1 for IO.
- **Return value:** `str` reply payload, `""` on timeout.
- **Note:** Restart the gripper to switch from RS-485 back to IO.

#### `set_gripper_enabled(enabled)`

- **Function:** Enable or disable the accessory.
- **Parameters:**
  - `enabled` (`int`): 1 enable, 0 disable.
- **Return value:** `str` reply payload, `""` on timeout.

#### `set_gripper_state(state, speed)`

- **Function:** Open or close the gripper.
- **Parameters:**
  - `state` (`int`): 0 open, 1 close.
  - `speed` (`int`): Accessory speed 1–100.
- **Return value:** `str` reply payload, `""` on timeout.

#### `set_gripper_value(value, speed)`

- **Function:** Set opening 0–100 and speed 1–100.
- **Parameters:**
  - `value` (`int`): Target position 0–100.
  - `speed` (`int`): Accessory speed 1–100.
- **Return value:** `str` reply payload, `""` on timeout.

#### `set_gripper_calibrate()`

- **Function:** Calibrate the gripper zero position.
- **Return value:** `str` reply payload, `""` on timeout.

#### `init_ele_gripper()`

- **Function:** Initialize the electric gripper.
- **Return value:** `str` reply payload, `""` on timeout.

#### `set_ele_gripper_open()`

- **Function:** Open the electric gripper.
- **Return value:** `str` reply payload, `""` on timeout.

#### `set_ele_gripper_close()`

- **Function:** Close the electric gripper.
- **Return value:** `str` reply payload, `""` on timeout.


### 8. Force-controlled gripper

Pass `ID` explicitly. The default gripper ID is `14`. After changing it, use the new ID for subsequent calls. For the gripper, hand and end module methods below, direct numeric conversion can raise `ValueError` on empty or nonnumeric replies. Invalid parameters can raise `MyCobot630ProDataException`.

#### `force_get_firmware(ID)`

- **Function:** Read firmware version.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `float` version or integer `255`.

#### `force_get_modified(ID)`

- **Function:** Read firmware revision.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `force_set_id(ID, value)`

- **Function:** Set a new gripper ID.
- **Parameters:**
  - `ID` (`int`): Current gripper ID, default 14, range 1–254.
  - `value` (`int`): New gripper ID, range 1–254.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_get_id(ID)`

- **Function:** Read the gripper ID.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `force_set_enabled(ID, value)`

- **Function:** Enable or disable the accessory.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): 1 enable, 0 disable.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_set_angle(ID, value)`

- **Function:** Set opening.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): Target position 0–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_get_angle(ID)`

- **Function:** Read opening.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `force_set_calibrate(ID)`

- **Function:** Calibrate zero position.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_get_gripper(ID)`

- **Function:** Read grasp state.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `0` moving, `1` reached, `2` holding, `3` dropped.

#### `force_set_torque(ID, value)`

- **Function:** Set torque parameter.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): Torque setting 0–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_get_torque(ID)`

- **Function:** Read torque parameter.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `force_set_open(ID, value)`

- **Function:** Set IO open position.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): Target position 0–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_get_open(ID)`

- **Function:** Read IO open position.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `force_set_close(ID, value)`

- **Function:** Set IO closed position.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): Target position 0–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_get_close(ID)`

- **Function:** Read IO closed position.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `force_set_speed(ID, value)`

- **Function:** Set speed.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): Accessory speed 1–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_get_speed(ID)`

- **Function:** Read speed.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `force_set_absangle(ID, value)`

- **Function:** Set absolute position parameter.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): Target position 0–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `force_pause(ID)`

- **Function:** Pause gripper motion.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int` device reply, code meanings unverified.

#### `force_resume(ID)`

- **Function:** Resume gripper motion.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int` device reply, code meanings unverified.

#### `force_stop(ID)`

- **Function:** Stop gripper motion.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int` device reply, code meanings unverified.

#### `froce_get_queuecount(ID)`

- **Function:** Read queue count. The method name starts with froce.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.


### 9. Three-finger hand

The joint keyword is spelled `Jiont` in Python and ranges from 1 to 6. Pass `ID` explicitly. The default gripper ID is `14`. After changing it, use the new ID for subsequent calls.

#### `hand_get_firmware(ID)`

- **Function:** Read firmware version.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `float` version or integer `255`.

#### `hand_get_modified(ID)`

- **Function:** Read firmware revision.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `hand_set_id(ID, value)`

- **Function:** Set a new gripper ID.
- **Parameters:**
  - `ID` (`int`): Current gripper ID, default 14, range 1–254.
  - `value` (`int`): New gripper ID, range 1–254.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_get_id(ID)`

- **Function:** Read the gripper ID.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `int`.

#### `hand_set_enabled(ID, value)`

- **Function:** Enable or disable the accessory.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `value` (`int`): 1 enable, 0 disable.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_set_joint_angle(ID, Jiont, value)`

- **Function:** Set joint position.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `Jiont` (`int`): Joint number 1–6, spelled Jiont in the Python signature.
  - `value` (`int`): Target position 0–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_get_joint_angle(ID, Jiont)`

- **Function:** Read joint position.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `Jiont` (`int`): Joint number 1–6, spelled Jiont in the Python signature.
- **Return value:** `int`.

#### `hand_set_joint_calibrate(ID, Jiont)`

- **Function:** Calibrate a joint.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `Jiont` (`int`): Joint number 1–6, spelled Jiont in the Python signature.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_get_state(ID)`

- **Function:** Read grasp state.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `0` moving, `1` reached, `2` holding, `3` dropped.

#### `hand_set_torque(ID, Jiont, value)`

- **Function:** Set joint torque parameter.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `Jiont` (`int`): Joint number 1–6, spelled Jiont in the Python signature.
  - `value` (`int`): Torque setting 0–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_get_torque(ID, Jiont)`

- **Function:** Read joint torque parameter.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `Jiont` (`int`): Joint number 1–6, spelled Jiont in the Python signature.
- **Return value:** `int`.

#### `hand_set_speed(ID, Jiont, value)`

- **Function:** Set joint speed.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `Jiont` (`int`): Joint number 1–6, spelled Jiont in the Python signature.
  - `value` (`int`): Accessory speed 1–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_get_speed(ID, Jiont)`

- **Function:** Read joint speed.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `Jiont` (`int`): Joint number 1–6, spelled Jiont in the Python signature.
- **Return value:** `int`.

#### `hand_set_fullangles(ID, angles, speed)`

- **Function:** Set all six joint positions and the movement speed.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `angles` (`list[int]`): Six joint positions, each 0–100.
  - `speed` (`int`): Accessory speed 1–100.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_get_fullangles(ID)`

- **Function:** Read all joint positions.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** List, `None` on parse failure.

#### `hand_set_catch(ID, pose, value, num=0)`

- **Function:** Select a gesture for the three-finger hand.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
  - `pose` (`int`): Gesture number 0–4.
  - `value` (`int`): 1–20 for pose 4, otherwise 0–5.
  - `num` (`int`): Sent to the controller only when positive, default `0`.
- **Return value:** `int` device reply, e.g. `1` on success.

#### `hand_get_model(ID)`

- **Function:** Identify hand side.
- **Parameters:**
  - `ID` (`int`): Gripper ID, default 14, range 1–254.
- **Return value:** `0` left, `1` right.


### 10. Five-finger hand

`ID` is a one-byte address (0–255). The five-finger hand accepts six angles.

#### `get_five_fingers_angles(ID)`

- **Function:** Read finger angles in degrees, scaled by 0.01 and rounded to two decimals.
- **Parameters:**
  - `ID` (`int`): Five-finger hand address 0–255.
- **Return value:** Float list, `255` for an empty reply or more than 64 values.

#### `set_five_fingers_angles(ID, angles)`

- **Function:** Send six target angles in J1–J6 order.
- **Parameters:**
  - `ID` (`int`): Five-finger hand address 0–255.
  - `angles` (`list[float]`): Six joint angles in degrees, with limits below.
- **Return value:** Always `1` on normal return, reply unchecked.
- **Note:** The joint limits in degrees are listed below.

| J1 (°) | J2 (°) | J3 (°) | J4 (°) | J5 (°) | J6 (°) |
|---|---|---|---|---|---|
| 2.26–36.76 | 100.22–178.37 | 97.81–176.06 | 101.38–176.54 | 98.84–174.86 | 0–90 |


### 11. End module

#### `get_end_firmware()`

- **Function:** Read firmware version.
- **Return value:** `float`, text `"25.5"` becomes integer `255`.

#### `get_end_modify()`

- **Function:** Read revision.
- **Return value:** `int`.

#### `get_end_bt_status()`

- **Function:** Read button state.
- **Return value:** `0` released, `1` pressed.

#### `set_end_color(red, green, blue)`

- **Function:** Set the end module RGB light color.
- **Parameters:**
  - `red` (`int`): Red intensity 0–255.
  - `green` (`int`): Green intensity 0–255.
  - `blue` (`int`): Blue intensity 0–255.
- **Return value:** `int` device reply, e.g. `1` on success.


### 12. Brakes and calibration

> **Maintenance warning** For qualified personnel only. Support the arm and load before releasing brakes to prevent a sudden drop. Verify the calibration pose before changing zero references.

#### `enable_manual_brake_control(enable=True)`

- **Function:** True enables manual brake control, False disables it. Both request brake engagement on all six joints.
- **Parameters:**
  - `enable` (`bool`): True enables manual brake control, False disables it, default `True`.
- **Return value:** `None`.

#### `release_joint_brake(joint, release=True)`

- **Function:** Control the brake on one joint.
- **Parameters:**
  - `joint` (`Joint`): Joint.J1 through Joint.J6.
  - `release` (`bool`): True releases the brake, False engages it, default `True`.
- **Return value:** `None`.

#### `set_servos_calibration()`

- **Function:** Calibrate the current pose as zero. The controller shuts down. Restart and reconnect afterwards.
- **Return value:** `str`, empty on success but also on timeout.
