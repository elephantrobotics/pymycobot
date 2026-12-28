# myArm 300 Pi Python API

[中文](myArm_300_zh.md)

## Connect and read joint angles

This guide covers the seven-axis myArm 300 Pi. Choose one connection method. Both examples read the current joint angles and close the connection.

**Serial**　`MyArm(port, baudrate="115200", timeout=0.1, debug=False)`

Set `port` to the local serial device, such as `/dev/ttyAMA0`. Defaults are 115200 baud and a read timeout of 0.1 seconds.

```python
from pymycobot import MyArm

arm = MyArm("/dev/ttyAMA0")
try:
    angles = arm.get_angles()
    if angles == -1:
        raise RuntimeError("No valid joint angle reply")
    print(angles)
finally:
    arm.close()
```

**Socket**　`MyArmSocket(ip, netport=9000, debug=False)`

Start a compatible Socket server on the Pi. Replace `ip` with its address and match `netport` to the listening port. Both connections support `debug=True` for communication logs.

```python
from pymycobot import MyArmSocket

arm = MyArmSocket("192.168.1.100")
try:
    angles = arm.get_angles()
    if angles == -1:
        raise RuntimeError("No valid joint angle reply")
    print(angles)
finally:
    arm.close()
```

## Python API reference

Unless noted, call these methods on `arm` with either connection. `None` means the method provides no result. Controller queries usually return `-1` when there is no valid reply. Communication or argument errors may raise exceptions. Check `is_in_position()` to confirm arrival. Direct servo methods use the separate return conventions in section 8.

**Joint and pose limits**

The table shows client joint limits in degrees. Poses use `[x, y, z, rx, ry, rz]`. X and Y range from −310 to 310 mm, Z from −140 to 480 mm, and each orientation angle from −180 to 180°. Passing these checks does not guarantee reachability or a safe path.

| J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|
| ±160 | −70 … 115 | ±170 | −113 … 75 | ±170 | ±115 | ±180 |

### 1. Connection and system status

#### `open()`

- **Connection:** Serial only.
- **Function:** Reopen a closed serial port.
- **Return value:** `None`.

#### `close()`

- **Function:** Close the serial port or socket.
- **Return value:** `None`.

#### `wait(t)`

- **Function:** Sleep locally for the specified time.
- **Parameters:**
  - `t` (`float`): Nonnegative delay in seconds.
- **Return value:** The current instance (`self`).

#### `get_system_version()`

- **Function:** Read the controller software version scaled by 0.1.
- **Return value:** `float`, or `-1` without a valid reply.

#### `power_on()`

- **Function:** Request power on. Check with `is_power_on()`.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `power_off()`

- **Function:** Request power off. Support the arm and load first.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `is_power_on()`

- **Function:** Check power status.
- **Return value:** `1` powered on, `0` off, or `-1` without a valid reply.

#### `read_next_error()`

- **Function:** Read controller fault information.
- **Return value:** Decoded list, or `-1` without a valid reply.

#### `set_fresh_mode(mode)`

- **Function:** Select how motion commands are processed.
- **Parameters:**
  - `mode` (`int`): 0 queued interpolation, 1 latest command first.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_fresh_mode()`

- **Function:** Read the motion command mode.
- **Return value:** `0` queued interpolation, `1` latest command first, or `-1` without a valid reply.

#### `get_transponder_mode()`

- **Function:** Read the serial forwarding mode.
- **Return value:** Serial returns the mode integer. Socket currently returns `None`.
- **Note:** Check the firmware mode definition. The Socket return value gives no mode information.

#### `set_transponder_mode(mode)`

- **Function:** Change forwarding mode. This can interrupt the control connection.
- **Parameters:**
  - `mode` (`int`): PICO defines 0 as transparent forwarding and 1 as normal communication. Check firmware first.
- **Return value:** `None`. No device acknowledgement is awaited.

### 2. Joint and Cartesian motion

#### `get_angles()`

- **Function:** Read angles in J1–J7 order.
- **Return value:** List of seven floats in degrees, or `-1` without a valid reply.

#### `send_angle(id, degree, speed)`

- **Socket signature:** `send_angle(id, degree, speed, _async=False)`
- **Function:** Move one joint to its target angle.
- **Parameters:**
  - `id` (`int`): Joint number 1–7.
  - `degree` (`float`): Target in degrees within the joint limits.
  - `speed` (`int`): Speed 1–100.
  - `_async` (`bool`): Socket only, default `False`. This implementation still waits for a reply.
- **Return value:** Decoded list for a valid reply or `-1` without one. This does not confirm arrival.

#### `send_angles(angles, speed)`

- **Socket signature:** `send_angles(angles, speed, _async=False)`
- **Function:** Send seven target joint angles.
- **Parameters:**
  - `angles` (`list[float]`): Seven joint angles in degrees ordered J1–J7.
  - `speed` (`int`): Speed 1–100.
  - `_async` (`bool`): Socket only, default `False`. This implementation still waits for a reply.
- **Return value:** Decoded list for a valid reply or `-1` without one. This does not confirm arrival.

#### `go_home()`

- **Connection:** Serial only.
- **Function:** Command all seven joints to 0° at speed 10. Check the entire path first.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_radians()`

- **Function:** Convert the seven joint angles to radians rounded to three decimals.
- **Return value:** List of seven radians. Conversion raises `TypeError` if the angle query returns `-1`.

#### `send_radians(radians, speed)`

- **Function:** Convert seven radian values to degrees and send them.
- **Parameters:**
  - `radians` (`list[float]`): Seven joint positions in radians.
  - `speed` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.
- **Note:** The Socket implementation retains a six-value validation call. Use `send_angles()` for seven-axis Socket commands until verified.

#### `get_coords(angles=None)`

- **Function:** Omit `angles` to read the current pose. Supplying joint angles requires firmware support.
- **Parameters:**
  - `angles` (`list[float]`): Seven joint angles in degrees ordered J1–J7, default `None`.
- **Return value:** Float list `[x, y, z, rx, ry, rz]` in mm and degrees, or `-1` without a valid reply.

#### `send_coord(id, coord, speed, _async=False)`

- **Function:** Change one pose component.
- **Parameters:**
  - `id` (`int`): 1–6 for X, Y, Z, RX, RY, RZ respectively.
  - `coord` (`float`): Target component in mm or degrees.
  - `speed` (`int`): Speed 1–100.
  - `_async` (`bool`): Keep the default. Reply handling still follows the command settings, default `False`.
- **Return value:** Decoded list for a valid reply or `-1` without one. This does not confirm arrival.

#### `send_coords(coords, speed, mode=None, _async=False)`

- **Function:** Send a target pose.
- **Parameters:**
  - `coords` (`list[float]`): Pose `[x, y, z, rx, ry, rz]` in mm and degrees.
  - `speed` (`int`): Speed 1–100.
  - `mode` (`int`): 0 joint interpolation, 1 linear interpolation, default `None`.
  - `_async` (`bool`): Keep the default. Reply handling still follows the command settings, default `False`.
- **Return value:** Reply list or `-1` when mode is omitted, `None` when mode is specified.

#### `is_in_position(data, id=0)`

- **Function:** Check whether the target angles or pose have been reached.
- **Parameters:**
  - `data` (`list[float]`): Seven joint angles or a six-component target pose.
  - `id` (`int`): 0 compares angles, 1 compares poses, default `0`.
- **Return value:** `1` reached, `0` not reached, or `-1` without a valid reply.

#### `sync_send_angles(degrees, speed, timeout=15)`

- **Function:** Send seven joint angles and poll for arrival.
- **Parameters:**
  - `degrees` (`list[float]`): Seven joint angles in degrees ordered J1–J7.
  - `speed` (`int`): Speed 1–100.
  - `timeout` (`float`): Polling timeout in seconds, starting before transmission, default `15`.
- **Return value:** Serial returns `1` for confirmed arrival or `0` on timeout. Socket returns `self` and can stop polling on `-1`. Verify arrival separately.

#### `sync_send_coords(coords, speed, mode=0, timeout=15)`

- **Socket signature:** `sync_send_coords(coords, speed, mode, timeout=15)`
- **Function:** Send a pose and poll for arrival.
- **Parameters:**
  - `coords` (`list[float]`): Pose `[x, y, z, rx, ry, rz]` in mm and degrees.
  - `speed` (`int`): Speed 1–100.
  - `mode` (`int`): 0 joint interpolation, 1 linear interpolation, default `0` on serial only. Required on Socket.
  - `timeout` (`float`): Polling timeout in seconds, starting before transmission, default `15`.
- **Return value:** Serial returns `1` for confirmed arrival or `0` on timeout. Socket returns `self` and can stop polling on `-1`. Verify arrival separately.

#### `is_moving()`

- **Function:** Check for motion.
- **Return value:** `1` moving, `0` stationary, or `-1` without a valid reply.

#### `pause()`

- **Function:** Pause motion.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `is_paused()`

- **Function:** Check whether motion is paused.
- **Return value:** `1` paused, `0` not paused, or `-1` without a valid reply.

#### `resume()`

- **Function:** Resume paused motion.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `stop()`

- **Function:** Request a motion stop.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_solution_angles()`

- **Function:** Read the null-space deflection angle.
- **Return value:** Serial returns a `float` in degrees. Socket returns an unscaled list.

#### `set_solution_angles(angle, speed)`

- **Function:** Set the null-space deflection angle.
- **Parameters:**
  - `angle` (`float`): Null-space deflection in degrees.
  - `speed` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.

### 3. Jogging and encoders

#### `jog_angle(joint_id, direction, speed)`

- **Function:** Jog a joint. Call `stop()` to end motion.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
  - `direction` (`int`): 0 decrease, 1 increase.
  - `speed` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `jog_coord(coord_id, direction, speed)`

- **Function:** Jog along a Cartesian axis. Call `stop()` to end motion.
- **Parameters:**
  - `coord_id` (`int`): 1–6 for X, Y, Z, RX, RY, RZ respectively.
  - `direction` (`int`): 0 decrease, 1 increase.
  - `speed` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `jog_absolute(joint_id, angle, speed)`

- **Function:** Jog a joint to an absolute angle.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
  - `angle` (`float`): Target in degrees within the joint limits.
  - `speed` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `jog_increment(joint_id, increment, speed)`

- **Function:** Jog a joint by a signed angle increment.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
  - `increment` (`float`): Signed angle increment in degrees.
  - `speed` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_encoder(joint_id)`

- **Function:** Read one joint encoder.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
- **Return value:** `int`, or `-1` without a valid reply.

#### `get_encoders()`

- **Function:** Read all joint encoders.
- **Return value:** Decoded list, or `-1` without a valid reply.

#### `set_encoder(joint_id, encoder, speed)`

- **Function:** Set a single encoder target.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
  - `encoder` (`int`): Target count within the servo limits.
  - `speed` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_encoders(encoders, sp)`

- **Function:** Send seven encoder targets together.
- **Parameters:**
  - `encoders` (`list[int]`): Seven counts in J1–J7 order. Drag mode checks 0–4096.
  - `sp` (`int`): Speed 1–100.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_encoders_drag(encoders, speeds)`

- **Function:** Send encoder positions and speeds recorded during drag teaching.
- **Parameters:**
  - `encoders` (`list[int]`): Seven counts in J1–J7 order. Drag mode checks 0–4096.
  - `speeds` (`list[int]`): Seven joint speeds, each 1–6000.
- **Return value:** `None`. No device acknowledgement is awaited.

### 4. Joint limits and servo status

#### `get_joint_min_angle(joint_id)`

- **Function:** Read the lower joint limit in degrees.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
- **Return value:** `float`, or `-1` without a valid reply.

#### `get_joint_max_angle(joint_id)`

- **Function:** Read the upper joint limit in degrees.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
- **Return value:** `float`, or `-1` without a valid reply.

#### `set_joint_min(id, angle)`

- **Function:** Set the lower joint limit within the existing upper limit.
- **Parameters:**
  - `id` (`int`): Joint number 1–7.
  - `angle` (`float`): Target in degrees within the joint limits.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_joint_max(id, angle)`

- **Function:** Set the upper joint limit within the existing lower limit.
- **Parameters:**
  - `id` (`int`): Joint number 1–7.
  - `angle` (`float`): Target in degrees within the joint limits.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `is_servo_enable(servo_id)`

- **Function:** Check whether a servo is enabled.
- **Parameters:**
  - `servo_id` (`int`): Joint servo number 1–7.
- **Return value:** `1` enabled, `0` if any queried servo is disabled, or `-1` without a valid reply.

#### `is_all_servo_enable()`

- **Function:** Check whether all servos are enabled.
- **Return value:** `1` enabled, `0` if any queried servo is disabled, or `-1` without a valid reply.

#### `release_all_servos(data=None)`

- **Function:** Release all joints. Support the arm and load first.
- **Parameters:**
  - `data` (`int`): Omit for damped release or use 1 for undamped release, default `None`.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `release_servo(servo_id, mode=None)`

- **Function:** Release one joint. Support the arm and load first.
- **Parameters:**
  - `servo_id` (`int`): Joint servo number 1–7.
  - `mode` (`int`): Omit for damped release or use 1 for undamped release, default `None`.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `focus_servo(servo_id)`

- **Function:** Enable one servo.
- **Parameters:**
  - `servo_id` (`int`): Joint servo number 1–7.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `joint_brake(joint_id)`

- **Function:** Brake a joint.
- **Parameters:**
  - `joint_id` (`int`): Joint number 1–7.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_servo_data(servo_id, data_id, mode=None)`

- **Function:** Read a servo register via the controller. Omit `mode` for the standard request.
- **Parameters:**
  - `servo_id` (`int`): Joint servo number 1–7.
  - `data_id` (`int`): Register address from the installed servo's register map.
  - `mode` (`int`): Default `None` omits the mode byte. Passing `0` (one byte) or `1` (two bytes) adds a mode byte and requires firmware support.
- **Return value:** `int`, or `-1` without a valid reply.

#### `set_servo_data(servo_id, data_id, value, mode=None)`

- **Function:** Write a servo register via the controller (`0x52`).
- **Parameters:**
  - `servo_id` (`int`): Joint servo number 1–7.
  - `data_id` (`int`): Register address. Check the servo's register map to confirm that the address is writable.
  - `value` (`int`): Value allowed by the register. The client checks for 0–4096. Single-byte writes are limited to 0–255.
  - `mode` (`int`): The default `None` sends one data byte and omits the mode byte. `0` selects single-byte mode and `1` selects two-byte mode.
- **Return value:** `None`. The client does not wait for acknowledgement, so the return value cannot confirm a successful write.
- **Note:** The protocol specifies a length field of `0x06` for `0x52`. Both serial and Socket clients send `0x05` when `mode` is omitted. Passing either `0` or `1` sends two data bytes and one mode byte, giving a length field of `0x07`. Confirm firmware compatibility with the frame format before writing.

#### `set_servo_calibration(servo_id)`

- **Function:** Calibrate the current position of a joint as zero. Use only at the calibration pose.
- **Parameters:**
  - `servo_id` (`int`): Joint servo number 1–7.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_four_pieces_zero()`

- **Function:** Set the four-piece motor assembly zero reference (`0xD7`). Requires the matching assembly at its calibration position.
- **Return value:** `1` success, `0` failure, or `-1` without a valid reply.

#### `get_servo_speeds()`

- **Function:** Read joint speeds in steps per second.
- **Return value:** Decoded list, or `-1` without a valid reply.

#### `get_servo_voltages()`

- **Function:** Read servo voltages in volts.
- **Return value:** List of floating-point voltages, or `-1` without a valid reply.

#### `get_servo_status()`

- **Function:** Read servo status. Zero indicates no corresponding fault.
- **Return value:** Decoded list, or `-1` without a valid reply.

#### `get_servo_temps()`

- **Function:** Read servo temperatures in °C.
- **Return value:** Decoded list, or `-1` without a valid reply.

### 5. Gripper and tool light

#### `set_gripper_state(flag, speed, _type_1=None)`

- **Function:** Open, close or release the gripper.
- **Parameters:**
  - `flag` (`int`): 0 open, 1 close, 254 release.
  - `speed` (`int`): Speed 1–100.
  - `_type_1` (`int`): Installed gripper type. The client accepts 1, 2, 3 or 4, default `None`.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_gripper_value(gripper_value, speed, gripper_type=None)`

- **Function:** Send a target gripper opening.
- **Parameters:**
  - `gripper_value` (`int`): Target opening 0–100.
  - `speed` (`int`): Speed 1–100.
  - `gripper_type` (`int`): Gripper type. The client accepts 1, 3 or 4, default `None`.
- **Return value:** Decoded list for a valid reply or `-1` without one. This does not confirm arrival.

#### `set_gripper_calibration()`

- **Function:** Set the current gripper position as zero. Check the model and calibration pose first.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_color(r, g, b)`

- **Function:** Set the tool RGB light.
- **Parameters:**
  - `r` (`int`): Red intensity 0–255.
  - `g` (`int`): Green intensity 0–255.
  - `b` (`int`): Blue intensity 0–255.
- **Return value:** `None`. No device acknowledgement is awaited.

### 6. Frames and motion type

#### `set_tool_reference(coords)`

- **Function:** Set the tool pose relative to the flange.
- **Parameters:**
  - `coords` (`list[float]`): Pose `[x, y, z, rx, ry, rz]` in mm and degrees.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_tool_reference()`

- **Function:** Read the tool frame pose.
- **Return value:** Float list `[x, y, z, rx, ry, rz]` in mm and degrees, or `-1` without a valid reply.

#### `set_world_reference(coords)`

- **Function:** Set the world frame pose.
- **Parameters:**
  - `coords` (`list[float]`): Pose `[x, y, z, rx, ry, rz]` in mm and degrees.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_world_reference()`

- **Function:** Read the world frame pose.
- **Return value:** Float list `[x, y, z, rx, ry, rz]` in mm and degrees, or `-1` without a valid reply.

#### `set_reference_frame(rftype)`

- **Function:** Select the reference frame.
- **Parameters:**
  - `rftype` (`int`): 0 base frame, 1 world frame.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_reference_frame()`

- **Function:** Read the reference frame selection.
- **Return value:** `0` base frame, `1` world frame, or `-1` without a valid reply.

#### `set_movement_type(move_type)`

- **Function:** Select motion type.
- **Parameters:**
  - `move_type` (`int`): 0 joint motion, 1 linear motion.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_movement_type()`

- **Function:** Read motion type.
- **Return value:** `0` joint motion, `1` linear motion, or `-1` without a valid reply.

#### `set_end_type(end)`

- **Function:** Select the end reference.
- **Parameters:**
  - `end` (`int`): 0 flange, 1 tool.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_end_type()`

- **Function:** Read the end reference selection.
- **Return value:** `0` flange, `1` tool, or `-1` without a valid reply.

### 7. Digital IO and Raspberry Pi GPIO

#### `set_digital_output(pin_no, pin_signal)`

- **Function:** Set a tool digital output.
- **Parameters:**
  - `pin_no` (`int`): Pin number for the selected interface and wiring.
  - `pin_signal` (`int`): 0 low, 1 high.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_digital_input(pin_no)`

- **Function:** Read a tool digital input.
- **Parameters:**
  - `pin_no` (`int`): Pin number for the selected interface and wiring.
- **Return value:** `0` low, `1` high, or `-1` without a valid reply.

#### `set_basic_output(pin_no, pin_signal)`

- **Function:** Set a base digital output.
- **Parameters:**
  - `pin_no` (`int`): Pin number for the selected interface and wiring.
  - `pin_signal` (`int`): 0 low, 1 high.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_basic_input(pin_no)`

- **Function:** Read a base digital input.
- **Parameters:**
  - `pin_no` (`int`): Pin number for the selected interface and wiring.
- **Return value:** `0` low, `1` high, or `-1` without a valid reply.

#### `gpio_init()`

- **Connection:** Serial only.
- **Function:** Load `RPi.GPIO` and select BCM numbering.
- **Return value:** `None`.

#### `gpio_output(pin, v)`

- **Connection:** Serial only.
- **Function:** Call `gpio_init()` first, then set a local output.
- **Parameters:**
  - `pin` (`int`): BCM pin number.
  - `v` (`int`): 0 low, 1 high.
- **Return value:** `None`.

#### `set_gpio_mode(mode)`

- **Connection:** Socket only.
- **Function:** Select GPIO numbering on the Socket server.
- **Parameters:**
  - `mode` (`str`): Numbering scheme `"BCM"` or `"BOARD"`.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_gpio_out(pin_no, mode)`

- **Connection:** Socket only.
- **Function:** Configure a remote GPIO direction.
- **Parameters:**
  - `pin_no` (`int`): Pin number for the selected interface and wiring.
  - `mode` (`str`): `"in"` for input or `"out"` for output.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `set_gpio_output(pin_no, state)`

- **Connection:** Socket only.
- **Function:** Set a remote GPIO level.
- **Parameters:**
  - `pin_no` (`int`): Pin number for the selected interface and wiring.
  - `state` (`int`): 0 low, 1 high.
- **Return value:** `None`. No device acknowledgement is awaited.

#### `get_gpio_in(pin_no)`

- **Connection:** Socket only.
- **Function:** Read a remote GPIO input.
- **Parameters:**
  - `pin_no` (`int`): Pin number for the selected interface and wiring.
- **Return value:** `0` low, `1` high, or `-1` without a valid reply.

### 8. Direct servo register access (maintenance)

**Serial only, with access to the servo bus.** These 20 methods come from `sms_sts` and use the serial port directly. Forwarding in normal controller mode is unverified. The `MyArmSocket` transport lacks the driver's `flush()`, `write()` and `read()` methods. Do not interleave these calls with controller commands.

- Addresses are decimal. One byte can encode 0–255. Check the servo model for valid settings and units. The baud register takes a code. Do not write 115200 directly.
- Record original values and verify the servo specifications before writes. The driver sends a broadcast command before writing. Baud changes can interrupt communication. Phase, PID and protection settings can affect movement and safeguards.
- Reads map only communication code `-2` to `None`. Other communication failures may yield `0`, and reads discard the servo error code. For writes returning a tuple, `result=0` means communication succeeded and `error=0` means no servo error was reported. Check `result` first.

#### `get_servo_baud(id)`

- **Connection:** Serial only.
- **Function:** Read baud rate code (decimal register 6).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_baud(id, value)`

- **Connection:** Serial only.
- **Function:** Write baud rate code (decimal register 6).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_response_speed(id)`

- **Connection:** Serial only.
- **Function:** Read return delay (decimal register 7).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_response_speed(id, value)`

- **Connection:** Serial only.
- **Function:** Write return delay (decimal register 7).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_max_temperature(id)`

- **Connection:** Serial only.
- **Function:** Read temperature limit (decimal register 13).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_max_temperature(id, value)`

- **Connection:** Serial only.
- **Function:** Write temperature limit (decimal register 13).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_max_voltage(id)`

- **Connection:** Serial only.
- **Function:** Read voltage limit (decimal register 14).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_max_voltage(id, value)`

- **Connection:** Serial only.
- **Function:** Write voltage limit (decimal register 14).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_phase(id)`

- **Connection:** Serial only.
- **Function:** Read phase (decimal register 18).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_phase(id, value)`

- **Connection:** Serial only.
- **Function:** Write phase (decimal register 18).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_pid(id)`

- **Connection:** Serial only.
- **Function:** Read PID gains (decimal register 21/23/22).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** `[P, I, D]` with `None` for each read reporting `-2`.

#### `set_servo_pid(id, pid)`

- **Connection:** Serial only.
- **Function:** Write PID gains (decimal register 21/23/22).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `pid` (`list[int]`): Three one-byte settings ordered `[P, I, D]`.
- **Return value:** `None`. Writes P, I and D in order and discards each result.

#### `get_servo_min_start(id)`

- **Connection:** Serial only.
- **Function:** Read minimum starting force (decimal register 24).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Integer decoded with sign bit 15, or `None` for communication code `-2`.

#### `set_servo_min_start(id, value)`

- **Connection:** Serial only.
- **Function:** Write minimum starting force (decimal register 24).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw two-byte encoding. Check the sign convention before writing.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_clockwise(id)`

- **Connection:** Serial only.
- **Function:** Read clockwise deadband (decimal register 26).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_clockwise(id, value)`

- **Connection:** Serial only.
- **Function:** Write clockwise deadband (decimal register 26).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_counter_clockwise(id)`

- **Connection:** Serial only.
- **Function:** Read counterclockwise deadband (decimal register 27).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_counter_clockwise(id, value)`

- **Connection:** Serial only.
- **Function:** Write counterclockwise deadband (decimal register 27).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.

#### `get_servo_d_time(id)`

- **Connection:** Serial only.
- **Function:** Read D control time (decimal register 81).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
- **Return value:** Raw `int` or `None` for communication code `-2`.

#### `set_servo_d_time(id, value)`

- **Connection:** Serial only.
- **Function:** Write D control time (decimal register 81).
- **Parameters:**
  - `id` (`int`): Individual servo bus ID.
  - `value` (`int`): Raw one-byte setting allowed by the servo.
- **Return value:** `(result, error)` with the communication result and servo error code.
