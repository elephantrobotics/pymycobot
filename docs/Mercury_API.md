# 6.1 Python API
[toc]
## 6.1.2 API usage instructions

Create a `Mercury` instance for the robot model before calling the API.

Interfaces normally return `-1` when a reply times out or no valid data is received. Serial or socket send errors still raise exceptions.

**Mercury A1 (single arm):**

```python
from pymycobot import Mercury

mc = Mercury('/dev/ttyAMA1')

print(mc.get_angles())
```

**Mercury B1 / X1 (dual arms):** Create a separate `Mercury` instance for each arm. The fixed serial ports are `/dev/left_arm` and `/dev/right_arm`.

```python
from pymycobot import Mercury

left_arm = Mercury('/dev/left_arm')
right_arm = Mercury('/dev/right_arm')

print(left_arm.get_angles())
print(right_arm.get_angles())
```

### 1. System Status

#### `get_system_version()`

- **function：** get system version
- **Return value：** system version

#### `get_robot_type()`

- **function：** get robot id

- **Return value：** Definition Rule: Actual machine model. For example, the Mercury A1 model is 4500

#### `get_atom_version()`

- **function：** Get the end version number
- **Return value：** End parameters(`float`)

#### `get_atom_modify_version()`

- **function：** Get the end modify version number
- **Return value：** End parameters(`int`)

#### `get_robot_status()`

- **function:** Upper computer error security status
- **Return value:** A status list. The 23-field format contains collision and motion flags, J1–J7 limit flags, J1–J7 motor error bits, and J1–J7 communication error bits. Each error field is `0` or a list of bit numbers.
- **Note:** For the 23-field format, collision, motion, limit and motor/communication error descriptions are printed; the original list is still returned. Other frame lengths retain their existing parsing.
- **Logging:** Descriptions are also logged at INFO level. File output depends on logging configuration; when the SDK configures logging, `debug=True` creates a log file.

#### `get_err_protect_status()`

- **Function:** Read the motor communication error protection switch.
- **Return value:** `1` - enabled (default); `0` - disabled.

#### `set_err_protect_status(status)`

- **Function:** Set the motor communication error protection switch. The
  setting is not saved after shutdown.
- **Parameters:** `status` (`int`): `1` - enable; `0` - disable.
- **Return value:** `1` - setting accepted; `0` - setting failed.
- **Note:** When enabled, a motor communication disconnection, overcurrent,
  or another monitored error interrupts the current task and activates
  protection.

#### `set_serial_baud(baud)`

- **Function:** Set the robot's main serial baud rate, then switch the local port and verify the readback. This is separate from tool 485 baud.
- **Parameter:** `baud` (int): 115200, 230400, 460800, 921600 or 1000000. Invalid values raise `MercuryDataException`.
- **Return value:** `1` on success; `0` if the device rejects the setting.
- **Note:** Failed confirmation raises `RuntimeError`; reconnect at the old or requested baud rate. Avoid concurrent serial access during the change. Setting is not supported in Socket mode.

#### `get_serial_baud()`

- **Function:** Read the main communication serial baud rate using `Mercury` or `MercurySocket`.
- **Return value:** Integer baud rate; `-1` if no valid reply is received.


### 2. Overall Status

#### `power_on()`

- **function:** atom open communication (default open)

  - Attentions： After executing poweroff or pressing emergency stop, it takes 7 seconds to power on and restore power

- **Return value:**
  - `1` - Power on completed.
  - `0` - Power on failed

#### `power_off()`

- **function:** Power off of the robotic arm

- **Return value:**
  - `1` - Power on completed.
  - `0` - Power on failed

#### `is_power_on()`

- **function:** judge whether robot arms is powered on or not

- **Return value:**
  - `1`: power on
  - `0`: power off
  - `-1`: error

#### `release_all_servos()`

- **function:** release all robot arms
  - Attentions：After the joint is disabled, it needs to be enabled to control within 1 second
- **Parameters**：`data`（optional）：The way to relax the joints. The default is damping mode, and if the 'data' parameter is provided, it can be specified as non damping mode (1- Undamping).
- **Return value:**
  - `1` - release completed.
  - `0` - release failed

#### `focus_all_servos()`

- **function:** Turn on robot torque output

  - **Return value:**
    - `1`: complete
    - `0`: failed
    - `-1`: error

#### `get_fresh_mode()`

- **function:** Query sports mode

- **Return value:** 
  - `0`: Interpolation mode
  - `1`: Refresh mode

#### `set_fresh_mode()`

- **function:** Set command refresh mode
  
- **Parameters:**
  - `1`: Always execute the latest command first.
  - `0`: Execute instructions sequentially in the form of a queue.


### 3.MDI Mode and Operation

#### `get_angles()`

- **function:** Get arm joint angles J1–J7.
- **Return value**: A list of seven angles.

#### `get_angle(joint_id)`

- **function:** Get single joint angle
- **Parameters**： `joint_id` (int): 1–7; on the X1 right arm, 11, 12 and 13 are also supported.
- **Return value:** The selected joint angle.

#### `send_angle(joint_id, angle, speed, _async=False)`

- **function:** send one degree of joint to robot arm
- **Parameters:**
  - `joint_id`: Joint ID.
  - `angle`: Target angle in degrees. SDK validation ranges:
    | Joint Id | range |
    | ---- | ---- |
    | 1 | -165 ~ 165 |
    | 2 | -50 ~ 120 |
    | 3 | -165 ~ 165 |
    | 4 | -165 ~ 1 |
    | 5 | -165 ~ 165 |
    | 6 | -75 ~ 255 |
    | 7 | -165 ~ 165 |
    | 11 (X1 chin) | -55 ~ 0 |
    | 12 (X1 head/neck) | -70 ~ 220 |
    | 13 (X1 waist) | -160 ~ 160 |
  - `speed`：the speed and range of the robotic arm's movement 1~100
  - `_async`: asynchronous mode, default `False`.
- **X1:** Control J11–J13 individually using the right-arm instance.

#### `send_angles(angles, speed)`

- **function：** Send all angles to all joints of the robotic arm
- **Parameters:**
  - `angles`: a list of seven angles for J1–J7; X1 J11–J13 are not included.
  - `speed`: (`int`) 1 ~ 100

#### `get_coords()`

- **function:** Obtain robot arm coordinates from a base based coordinate system
- **Return value:** a float list of coord:[x, y, z, rx, ry, rz]

#### `send_coord(id, coord, speed)`

- **function:** send one coord to robot arm
- **Parameters:**
  - `id`:send one coord to robot arm, 1-6 corresponds to [x, y, z, rx, ry, rz]
  - `coord`: coord value(`float`)
    | Coord Id | range |
    | ---- | ---- |
    | 1 | -466 ~ 466 |
    | 2 | -466 ~ 466 |
    | 3 | -240 ~ 531 |
    | 4 | -180 ~ 180 |
    | 5 | -180 ~ 180 |
    | 6 | -180 ~ 180 |
  - `speed`: (`int`) 1-100

#### `send_coords(coords, speed, mode)`

- **function:**: Send overall coordinates and posture to move the head of the robotic arm from its original point to your specified point
- **Parameters:**
  - coords: ： a list of coords value `[x,y,z,rx,ry,rz]`,length6
  - speed`(int)`: 1 ~ 100

#### `pause(deceleration=False)`

- **function:** Control the instruction to pause the core and stop all movement instructions
- **Parameters:**
  - deceleration: ： Whether to slow down and stop. Defaults to False.
- **Return value**:
  - `1` - stopped
  - `0` - not stop
  - `-1` - error

#### `is_paused()`

- **function:** Check if the program has paused the move command
- **Return value:**
  - `1` - paused
  - `0` - not paused
  - `-1` - error

#### `is_motor_pause()`

- **Function:** Read motor pause status.
- **Return value:** `1` - paused and resumable with `resume()`; `0` - not paused.

#### `resume()`

- **function:** resume the robot movement and complete the previous command

#### `stop(deceleration=False)`

- **function:** stop all movements of robot
- **Parameters:**
  - deceleration: ： Whether to slow down and stop. Defaults to False.
- **Return value**:
  - `1` - stopped
  - `0` - not stop
  - `-1` - error

#### `is_in_position(data, flag)`

- **function** : judge whether in the position.
- **Parameters:**
  - data: Provide a set of data that can be angles or coordinate values. If the input angle length range is 7, and if the input coordinate value length range is 6
  - flag data type (value range 0 or 1)
    - `0`: angle
    - `1`: coord
- **Return value**:
  - `1` - true
  - `0` - false
  - `-1 ` - error

#### `is_moving()`

- **function:** judge whether the robot is moving
- **Return value:**
  - `1` moving
  - `0` not moving
  - `-1` error

### 4. JOG Mode and Operation

#### `jog_angle(joint_id, direction, speed)`

- **function:** jog control angle
- **Parameters**:
  - `joint_id`: Represents the joints of the robotic arm, represented by joint IDs ranging from 1 to 7
  - `direction(int)`: To control the direction of movement of the robotic arm, input `0` as negative value movement and input `1` as positive value movement
  - `speed`: 1 ~ 100

#### `jog_coord(coord_id, direction, speed)`

- **function:** jog control coord.
- **Parameters:**
  - `coord_id`: (`int`) Coordinate range of the robotic arm: 1~6
  - `direction`:(`int`) To control the direction of machine arm movement, `0` - negative value movement, `1` - positive value movement
  - `speed`: 1 ~ 100

#### `jog_increment_angle(joint_id, increment, speed)`

- **function:** Single joint angle increment control
- **Parameters**:
  - `joint_id`: 1-7
  - `increment`: Incremental movement based on the current position angle
  - `speed`: 1 ~ 100

#### `jog_increment_coord(coord_id, increment, speed)`

- **function:** Single joint angle increment control
- **Parameters**:
  - `joint_id`: axis id 1 - 6.
  - `increment`: Incremental movement based on the current position coord
  - `speed`: 1 ~ 100

### 5. Coordinate controlled attitude deviation angle

#### `get_solution_angles()`

- **function:** Obtain the value of zero space deflection angle
- **Return value**：Zero space deflection angle value

#### `set_solution_angles(angle, speed)`

- **function:** Obtain the value of zero space deflection angle

- **Parameters:**

  - ` angle` : Input the angle range of joint 1, angle range -90 to 90

  - `speed` : 1 - 100.

### 6. Joint software limit operation

#### `get_joint_min_angle(joint_id)`

- **function:** Read the minimum joint angle
- **Parameters:**
  - ` joint_id` : Enter joint ID (range 1-7)
- **Return value**：`float` Angle value

#### `get_joint_max_angle(joint_id)`

- **function:** Read the maximum joint angle
- **Parameters:**
  - ` joint_id` : Enter joint ID (range 1-7)
- **Return value:** `float` Angle value

#### `set_joint_min(id, angle)`

- **function:** Set minimum joint angle limit
- **Parameters:**
  - `id` : Enter joint ID (range 1-7)
  - `angle`: Refer to the limit information of the corresponding joint in the [send_angle()](#send_angleid-degree-speed) interface, which must not be less than the minimum value

#### `set_joint_max(id, angle)`

- **function:** Set minimum joint angle limit
- **Parameters:**
  - `id` : Enter joint ID (range 1-7)
  - `angle`: Refer to the limit information of the corresponding joint in the [send_angle()](#send_angleid-degree-speed) interface, which must not be greater than the maximum value

### 7. Joint motor control

#### `is_servo_enable(servo_id)`

- **function:** Detecting joint connection status
- **Parameters:** ` servo id` 1-7
- **Return value:**
  - `1`: Connection successful
  - `0`: not connected
  - `-1`: error

#### `is_all_servo_enable()`

- **function:** Detect the status of all joint connections
- **Return value:**
  - `1`: Connection successful
  - `0`: not connected
  - `-1`: error

#### `set_servo_calibration(servo_id)`

- **function:** The current position of the calibration joint actuator is the angle zero point
- **Parameters**:
  - `servo_id`: 1 - 7

#### `release_servo(servo_id)`

- **function:** Set the specified joint torque output to turn off
- **Parameters**:
  - `servo_id`: 1 ~ 7
- **Return value:**
  - `1`: release successful
  - `0`: release failed
  - `-1`: error

#### `focus_servo(servo_id)`

- **function**: Set the specified joint torque output to turn on
- **Parameters**: `servo_id`: 1 ~ 7
- **Return value:**
  - `1`: focus successful
  - `0`: focus failed
  - `-1`: error

#### `set_break（joint_id, value）`

- **function:** Set break point
- **Parameters**：
  - `joint_id`: int. joint id 1 - 7
  - `value`: int. 0 - disable, 1 - enable
- **Return value:** 0 : faile; 1 : success

#### `get_servo_speeds()`

- **function**：Get the movement speed of all joints
- **Return value**： unit step/s

#### `get_servo_currents()`

- **function**：Get the movement current of all joints
- **Return value**： 0 ~ 5000 mA

#### `get_servo_status()`

- **function**：Get the movement status of all joints
- **Return value**： a value of 0 means no error

#### `servo_restore(joint_id)`

- **function**：Clear joint abnormalities
- **Parameters**：
  - `joint_id`: int. joint id 1 - 7

### 8. Robotic arm end IO control

#### `set_digital_output(pin_no, pin_signal)`

- **function:** set IO statue
- **Parameters**
  - `pin_no` (int): Pin number
  - `pin_signal` (int): 0 / 1

#### `get_digital_input(pin_no)`

- **function:** read IO statue
- **Parameters**: `pin_no` (int)
- **Return value**: signal

### 9. Robotic arm end gripper control

#### `set_gripper_state(flag, speed, _type_1=None)`

- **function**: Adaptive gripper enable

- **Parameters**:

  - `flag (int) `: 0 - open 1 - close, 254 - release

  - `speed (int)`: 1 ~ 100

  - `_type_1 (int)`:

    - `1` : Adaptive gripper (default state is 1)

    - `2` : A nimble hand with 5 fingers

    - `3` : Parallel gripper

    - `4` : Flexible gripper

#### `set_gripper_value(gripper_value, speed, gripper_type=None)`

- **function**: Set the gripper value

- **Parameters**:

  - `gripper_value (int) `: 0 ~ 100

  - `speed (int)`: 1 ~ 100

  - `gripper_type (int)`:

    - `1` : Adaptive gripper (default state is 1)

    - `2` : A nimble hand with 5 fingers

    - `3` : Parallel gripper

    - `4` : Flexible gripper

#### `set_gripper_calibration()`

- **function**: Set the current position of the gripper to zero

#### `set_gripper_enabled(value)`

- **function**: Adaptive gripper enable setting
- **Parameters**:
  - `value` 1: Enable 0: Release

#### `set_gripper_mode(mode)`

- **function**: Set gripper mode
- **Parameters**:
  - `value` :
    - 0: Transparent transmission mode
    - 1: normal mode

#### `get_gripper_mode()`

- **function**: Get gripper mode
- **Return value**:
  - 0: Transparent transmission mode
  - 1: normal mode

### 10. Button function at the end of the robot arm

#### `is_btn_clicked()`

- **function**: Get the status of the button at the end of the robot arm
- **Return value**:
  - 0: no clicked
  - 1: clicked

#### `set_color(r, g, b)`

- **function**: Set the color of the end light of the robotic arm

- **Parameters**:

  - `r (int)`: 0 ~ 255

  - `g (int)`: 0 ~ 255

  - `b (int)`: 0 ~ 255

<!-- **7.8** `get_zero_pos()`

- **function**: Read the zero encoder value
- **Return value:** `list   `The value of the zero encoder for seven joints

**7.9** `is_init_calibration()`

- **function**: Check if the zero position has been set
- **Return value:** `bool`，True if the robot has been initialized for calibration, otherwise False -->

### 11. Drag Teaching

#### `drag_teach_save()`

- **function:** Start recording and dragging teaching points.
  - Note: In order to display the best sports effect, the recording time should not exceed 90 seconds

#### `drag_teach_pause()`

- **function:** Pause sampling

#### `drag_teach_execute()`

- **function:** Start dragging the teach-in point, executing it only once.

### 12. Cartesian space coordinate parameter setting

#### `set_tool_reference(coords)`

- **function:** Set tool coordinate system.
- **Parameters**：`coords`: (`list`) [x, y, z, rx, ry, rz].
- **Return value:** NULL

#### `get_tool_reference(coords)`

- **function:** Get tool coordinate system.
- **Return value:** `oords`: (`list`) [x, y, z, rx, ry, rz]

#### `set_world_reference(coords)`

- **function:** Set world coordinate system.
- **Parameters**：`coords`: (`list`) [x, y, z, rx, ry, rz].
- **Return value:** NULL

#### `get_world_reference()`

- **function:** Get world coordinate system.
- **Return value:** `list` [x, y, z, rx, ry, rz].

#### `set_reference_frame(rftype)`

- **function:** Set base coordinate system.
- **Parameters：**`rftype`: 0 - base 1 - tool.

#### `get_reference_frame()`

- **function:** Set base coordinate system.
- **Return value:**
  - `0` - base
  - `1` - tool.

#### `set_movement_type(move_type)`

- **function:** Set movement type.
- **Parameters**：
  - `move_type`: 1 - movel, 0 - moveJ.

#### `get_movement_type()`

- **function:** Get movement type.
- **Return value:**
  - `1` - movel
  - `0` - moveJ

#### `set_end_type(end)`

- **function:** Get end coordinate system
- **Parameters:**
  - `end (int)`: `0` - flange, `1` - tool

#### `get_end_type()`

- **function:** Obtain the end coordinate system
- **Return value:**
  - `0` - flange
  - `1` - tool

### 13. Circular motion

#### `write_move_c(transpoint, endpoint, speed)`

- function：Arc trajectory motion
- Parameters：
  `transpoint(list)`：Arc passing through point coordinates
  `endpoint (list)`：Arc endpoint coordinates
  ` speed(int)`： 1 ~ 100

### 14. Set bottom IO input/output status

#### `set_basic_output(pin_no, pin_signal)`

- **function**：Set Base IO Output
- **Parameters**：
  - `pin_no` (`int`) Pin port number, range 1 ~ 6
  - `pin_signal` (`int`): 0 - low. 1 - high

#### `get_basic_input(pin_no)`

- **function:** Read base IO input, range 1 ~ 6
- **Parameters:**
  - `pin_no` (`int`) pin number
- **Return value:** 0 - low. 1 - high

### 15. Set up 485 communication at the end of the robotic arm

#### `tool_serial_restore()`

- **function**：485 factory reset

#### `tool_serial_ready()`

- **function:** Set up 485 communication
- **Return value:** 0 : not set 1 : Setup completed

#### `tool_serial_available()`

- **function:** Set up 485 communication
- **Return value:** 0-Normal 1-Robot triggered collision detection

#### `tool_serial_read_data()`

- **function:** Read fixed length data. Before reading, read the buffer length first. After reading, the data will be cleared
- **Parameters**： data_len (int): The number of bytes to be read, range 1 ~ 45
- **Return value:** 0 : not set 1 : Setup completed

#### `tool_serial_write_data()`

- **function:** End 485 sends data， Data length range is 1 ~ 45 bytes
- **Return value:** 0-Normal 1-Robot triggered collision detection

#### `tool_serial_flush()`

- **function:** Clear 485 buffer
- **Return value:** 0-Normal 1-Robot triggered collision detection

#### `tool_serial_peek()`

- **function:** View the first data in the buffer, the data will not be cleared
- **Return value:** 1 byte data

#### `tool_serial_set_baud(baud)`

- **function:** Set 485 baud rate, default 115200
- **Note:** On Mercury, `tool_serial_ready()` is sent after the baud-setting command even when it returns failure or times out.
- **Parameters**: baud (int): baud rate
- **Return value:** Mercury returns the `tool_serial_ready()` result; this does not confirm that the baud-setting command succeeded.

#### `tool_serial_set_timeout(max_time)`

- **function:** Set the 485 timeout in milliseconds (default 10000 ms).
- **Parameters**: max_time (int): timeout from 1000 to 10000 ms.
- **Return value:** NULL


#### `get_tool_config()`

- **Function:** Read the tool 485 baud rate and timeout.
- **Return value:** `[baud_rate, timeout_ms]`.

### 16. myGripper F100 force gripper

#### `set_pro_gripper(gripper_address, value=0, has_return=False, gripper_id=14)`

- **Function:** Write a gripper register; permitted values depend on the address.

- **Parameters:**
  - `gripper_address`: register address; common addresses are listed below.
  - `value`: register value; range depends on address
  - `has_return`: defaults to False
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

| Function | `gripper_address` | `value` |
| --- | --- | --- |
| Set gripper ID | 3 | 1–254 |
| Set enable state | 10 | 0 off; 1 on |
| Set clockwise running error | 21 | 0–16 |
| Set counterclockwise running error | 23 | 0–16 |
| Set minimum starting force | 25 | 0–254 |
| Set IO output | 29 | 0, 1, 16 or 17 |
| Set IO open angle | 30 | 0–100 |
| Set IO close angle | 31 | 0–100 |
| Set servo deadband | 41 | 0–100 |
| Set gripping current parameter | 43 | 100–300 |

#### `get_pro_gripper(gripper_address, gripper_id=14)`

- **Function:** Read a gripper register.

- **Parameters:**
  - `gripper_address`: register address; common addresses are listed below.
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** The value for the requested address, listed below; `-1` indicates failure or no reply.

| Function | `gripper_address` | Returned value |
| --- | --- | --- |
| Read firmware major version | 1 | Major version |
| Read firmware minor version | 2 | Minor version |
| Read gripper ID | 4 | ID |
| Read clockwise running error | 22 | Error value |
| Read counterclockwise running error | 24 | Error value |
| Read minimum starting force | 26 | Force value |
| Read IO open angle | 34 | Angle |
| Read IO close angle | 35 | Angle |
| Read queued data count | 40 | Count |
| Read servo deadband | 42 | Deadband |
| Read gripping current parameter | 44 | Current parameter |

#### `set_pro_gripper_angle(gripper_angle, gripper_id=14)`

- **Function:** Set angle.

- **Parameters:**
  - `gripper_angle`: angle, range 0–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_pro_gripper_angle(gripper_id=14)`

- **Function:** Read angle.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `int` 0 ~ 100; `-1` indicates failure or no reply.

#### `set_pro_gripper_open(gripper_id=14)`

- **Function:** Open (100)/close (0).

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `set_pro_gripper_close(gripper_id=14)`

- **Function:** Open (100)/close (0).

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `set_pro_gripper_calibration(gripper_id=14)`

- **Function:** Calibrate zero/read status.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_pro_gripper_status(gripper_id=14)`

- **Function:** Calibrate zero/read status.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:**
  - `0` - Moving.
  - `1` - Stopped moving, no object was detected.
  - `2` - Stopped moving, object was detected.
  - `3` - After the object was detected, it fell.
  - `-1` - read failed or no reply.

#### `set_pro_gripper_torque(torque, gripper_id=14)`

- **Function:** Set torque.

- **Parameters:**
  - `torque`: torque, range 0–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_pro_gripper_torque(gripper_id=14)`

- **Function:** Read torque.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** (`int`) 100 ~ 300; `-1` indicates failure or no reply.

#### `set_pro_gripper_speed(speed, gripper_id=14)`

- **Function:** Set speed.

- **Parameters:**
  - `speed`: speed, range 1–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_pro_gripper_speed(gripper_id=14)`

- **Function:** Read speed.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** Gripper default movement speed, range 1 ~ 100.; `-1` indicates failure or no reply.

#### `set_pro_gripper_abs_angle(angle, gripper_id=14)`

- **Function:** Set absolute angle.

- **Parameters:**
  - `angle`: angle, range 0–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `set_pro_gripper_pause(gripper_id=14)`

- **Function:** Pause/resume/stop movement.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `set_pro_gripper_resume(gripper_id=14)`

- **Function:** Pause/resume/stop movement.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `set_pro_gripper_stop(gripper_id=14)`

- **Function:** Pause/resume/stop movement.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).



### 17. myGripper H100 three-finger gripper

#### `get_hand_firmware_major_version(gripper_id=14)`

- **Function:** Read firmware major/minor version.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** (`float`) Major version number.; `-1` indicates failure or no reply.

#### `get_hand_firmware_minor_version(gripper_id=14)`

- **Function:** Read firmware major/minor version.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** Minor version number.; `-1` indicates failure or no reply.

#### `set_hand_gripper_id(new_hand_id, gripper_id=14)`

- **Function:** Set gripper ID.

- **Parameters:**
  - `new_hand_id`: new gripper ID, range 1–254
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_id(gripper_id=14)`

- **Function:** Read gripper ID.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** Integer representing the gripper ID.; `-1` indicates failure or no reply.

#### `set_hand_gripper_angle(hand_id, gripper_angle, gripper_id=14)`

- **Function:** Set one joint angle.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_angle`: angle, range 0–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_angle(hand_id, gripper_id=14)`

- **Function:** Read one joint angle.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `gripper_angle` (`int`) 0 ~ 100; `-1` indicates failure or no reply.

#### `set_hand_gripper_angles(angles, speed, gripper_id=14)`

- **Function:** Set all joint angles.

- **Parameters:**
  - `angles`: six integer angles, each 0–100
  - `speed`: speed, range 1–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_angles(gripper_id=14)`

- **Function:** Read all joint angles.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** List of 6 integers (0 ~ 100); `-1` indicates failure or no reply.

#### `set_hand_gripper_torque(hand_id, torque, gripper_id=14)`

- **Function:** Set joint torque.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `torque`: torque, range 0–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_torque(hand_id, gripper_id=14)`

- **Function:** Read joint torque.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `torque_value` (`int`) 100 ~ 300; `-1` indicates failure or no reply.

#### `set_hand_gripper_calibrate(hand_id, gripper_id=14)`

- **Function:** Calibrate a joint's zero position.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_status(gripper_id=14)`

- **Function:** Status: 0 moving, 1 stopped without an object, 2 holding an object, 3 object dropped.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:**
  - 0 - Moving
  - 1 - Stopped, no clamping
  - 2 - Stopped, clamping detected
  - 3 - Object fell after clamping
  - `-1` - read failed or no reply.

#### `set_hand_gripper_enabled(flag, gripper_id=14)`

- **Function:** Set enable state, 0 or 1.

- **Parameters:**
  - `flag`: enable state, 0 or 1
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `set_hand_gripper_speed(hand_id, speed, gripper_id=14)`

- **Function:** Set speed/read default speed.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `speed`: speed, range 1–100
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_default_speed(hand_id, gripper_id=14)`

- **Function:** Set speed/read default speed.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** Default speed (`int`) 1 ~ 100; `-1` indicates failure or no reply.

#### `set_hand_gripper_p(hand_id, value, gripper_id=14)`

- **Function:** Set P.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `value`: parameter value, range 0–254
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_p(hand_id, gripper_id=14)`

- **Function:** Read P.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `value` (`int`) 0 ~ 254; `-1` indicates failure or no reply.

#### `set_hand_gripper_i(hand_id, value, gripper_id=14)`

- **Function:** Set I.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `value`: parameter value, range 0–254
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_i(hand_id, gripper_id=14)`

- **Function:** Read I.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `value` (`int`) 0 ~ 254; `-1` indicates failure or no reply.

#### `set_hand_gripper_d(hand_id, value, gripper_id=14)`

- **Function:** Set D.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `value`: parameter value, range 0–254
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_d(hand_id, gripper_id=14)`

- **Function:** Read D.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `value` (`int`) 0 ~ 254; `-1` indicates failure or no reply.

#### `set_hand_gripper_min_pressure(hand_id, value, gripper_id=14)`

- **Function:** Set minimum starting force.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `value`: parameter value, range 0–254
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_min_pressure(hand_id, gripper_id=14)`

- **Function:** Read minimum starting force.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `value` (`int`) 0 ~ 254; `-1` indicates failure or no reply.

#### `set_hand_gripper_clockwise(hand_id, value, gripper_id=14)`

- **Function:** Set clockwise parameter.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `value`: parameter value, range 0–16
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_clockwise(hand_id, gripper_id=14)`

- **Function:** Read clockwise parameter.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `value` (`int`) 0 ~ 16; `-1` indicates failure or no reply.

#### `set_hand_gripper_counterclockwise(hand_id, value, gripper_id=14)`

- **Function:** Set counterclockwise parameter.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `value`: parameter value, range 0–16
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_gripper_counterclockwise(hand_id, gripper_id=14)`

- **Function:** Read counterclockwise parameter.

- **Parameters:**
  - `hand_id`: joint ID, range 1–6
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `value` (`int`) 0 ~ 16; `-1` indicates failure or no reply.

#### `set_hand_gripper_pinch_action_speed_consort(pinch_pose, rank_mode, idle_flag=None, gripper_id=14)`

- **Function:** Set pinch pose (0–4), closure level (0–5), and optional idle flag (`None` or 1).

- **Parameters:**
  - `pinch_pose`: pinch pose: 0 zero, 1 index/thumb, 2 middle/thumb, 3 index/middle, 4 all fingers
  - `rank_mode`: closure level, range 0–5
  - `idle_flag`: defaults to None; 1 permits idle finger control
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `1` success; `0` failure; `-1` no reply (failure).

#### `get_hand_model(gripper_id=14)`

- **Function:** Read hand model: 0 left, 1 right.

- **Parameters:**
  - `gripper_id`: gripper ID, default 14, range 1–254
- **Return value:** `0` left hand; `1` right hand; `-1` read failed or no reply.
