# MyCobot 280

[toc]

## Python API usage instaructions

API (Application Programming Interface), also known as Application Programming Interface functions, are predefined functions. When using the following function interfaces, please import our API library at the beginning by entering the following code, otherwise it will not run successfully:

```python
# Example
from pymycobot import MyCobot280

mc = MyCobot280('COM3')

# Gets the current angle of all joints
angles = mc.get_angles()
print(angles)

# Set 1 joint to move to 40 and speed to 20
mc.send_angle(1, 40, 20)
```

### Arduino UNO R4 WiFi

For the UNO R4 WiFi base (firmware V1.0.0 or later), pass `uno_r4=True` to validate the base IO pins against the R4 pinout. Omitting the option or passing `False` selects M5 pin validation. This option only affects pin checks for A0–A3. Communication, WiFi setup and motion control are unchanged. Do not combine it with `unoq_bridge=True`.

USB serial defaults to 115200 baud. Choose one connection below and substitute your serial port or IP address.

```python
from pymycobot import MyCobot280, MyCobot280Socket

mc = MyCobot280("COM3", uno_r4=True)
# mc = MyCobot280Socket("192.168.1.100", 9000, uno_r4=True)
print(mc.get_basic_version())         # 1.0
print(mc.get_basic_modify_version())  # 0
print(mc.get_basic_io_mode(14))       # [14, 255]
```

Connect the R4 to a 2.4 GHz WiFi network on the same LAN as the computer. The LED matrix displays OK while disconnected and scrolls the IP address once connected. The default TCP port is 9000. The board accepts one TCP client at a time. USB and TCP can operate simultaneously. Each reply returns over the connection that sent the command.

The R4 lacks the M5 TOF, general-purpose I2C, LCD and physical button features. `get_tof_distance()`, `get_i2c_data()` and `set_i2c_data()` are for the M5 only.

### Arduino UNO Q Connection Modes

When using myCobot 280 with Arduino UNO Q, choose the initialization method according to where the Python program runs.

| Python Runtime Location | Recommended Class | Communication Path |
| --- | --- | --- |
| PC / host computer | `MyCobot280Socket` | PC TCP -> UNO Q socket server -> `XferBridgeMsg` -> firmware |
| UNO Q Debian / App Lab | `MyCobot280` | Python Bridge RPC -> `XferBridgeMsg` -> firmware |

The UNO Q firmware side does not instantiate `pymycobot` directly. The firmware only needs to provide `XferBridgeMsg`; the Python program runs on either the PC or the UNO Q Linux/App Lab environment.

#### Local Control on UNO Q Debian / App Lab

When the Python program runs in the UNO Q Debian or App Lab environment, use Bridge RPC mode:

```python
from pymycobot import MyCobot280

mc = MyCobot280(unoq_bridge=True)

print(mc.get_system_version())
print(mc.get_angles())
mc.send_angle(5, 0, 60)
```

- When `unoq_bridge=True`, the library does not open or check the `/dev/mycobot` serial device.
- `baudrate` is optional and defaults to `1000000`; pass it explicitly only when overriding the default.
- `timeout` is specified in seconds and is converted to milliseconds for Bridge RPC.
- This mode requires `arduino.app_utils.Bridge` in the UNO Q environment. Do not enable it on a normal PC environment where this module is not installed.
- The firmware must provide `XferBridgeMsg(frame_hex, timeout_ms, baudrate)` and transparently pass through myCobot protocol frames.
- Firmware response `FE FE 03 5B 01 FA` means timeout, and `FE FE 03 5B 02 FA` means partial frame. When `debug=True` is enabled, `_bridge_error` and the raw frame are written to the log.

Normally, only `unoq_bridge=True` is required for initialization. In Bridge mode, the `port` argument is kept only for compatibility with existing code and is not used to access a serial device.

#### Remote TCP Control from a PC

When the Python program runs on a PC and the robot is connected to UNO Q, start the socket server on UNO Q and use `MyCobot280Socket` on the PC:

```python
from pymycobot import MyCobot280Socket

mc = MyCobot280Socket("192.168.1.218", 9000, timeout=1.0)

print(mc.get_angles())
mc.send_angle(5, 0, 60)
```

The UNO Q socket server example is [Server_280_UNOQ.py](../demo/Server_280_UNOQ.py). It uses `XferBridgeMsg` internally to communicate with the firmware. The PC client still sends and receives the original myCobot protocol frames, so the upper-level API remains the same as normal `MyCobot280Socket` usage.

In TCP mode, firmware timeout or partial-frame responses are also logged by the UNO Q socket server as `_bridge_error` with the raw error frame for field diagnostics.

### 1. System Status

#### `get_modify_version()`

- **Function:** Check the robot correction version

- **Return value:** Corrected version number

#### `clear_queue()`

- **Function:** Clear the queue data

- **Return value:** 1

#### `check_async_or_sync()`

- **Function:** Check whether it is synchronous or asynchronous

- **Return value:**

  - `1`: synchronous

  - `0`: asynchronous

#### `get_system_version()`

- **function：** get system version
- **Return value：** system version

#### `get_basic_version()`

- **function：** Get the M5 or UNO R4 WiFi base firmware version
- **Return value：** `float` firmware version

#### `get_basic_modify_version()`

- **function：** Get basic firmware modify version
- **Return value：** `int` modify version. Returns `-1` if the read fails

#### `get_error_information()`

- **function：** Obtaining robot error information

- **Return value：** 
    - 0: No error message.
    - 1 ~ 6: The corresponding joint exceeds the limit position.
    - 16 ~ 19: Collision protection.
    - 32: Kinematics inverse solution has no solution.
    - 33 ~ 34: Linear motion has no adjacent solution.

#### `clear_error_information()`

- **function:** Clear robot error message

#### `get_reboot_count()`

- **function:** Get the number of times the machine has been restarted (calculated from the time the firmware is burned)
- **Return value:** `int` Number of restarts

### 2. Overall Status

#### `power_on()`

- **function:** atom open communication (default open)

- **Return value:**
  - `1` - Power on completed.

#### `power_off()`

- **function:** Power off of the robotic arm

- **Return value:**
  - `1` - Power on completed.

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

#### `focus_servo(servo_id)`

- **function:** Power on designated servo

- **Parameters:** 
  - `servo_id:` int, 1-6

- **Return value:**
  - `1`: complete


#### `read_next_error()`

- **function:** Robot Error Detection

- **Return value:** list len 6
  - `0`: No abnormality
  - `1`: Communication disconnected
  - `2`: Unstable communication
  - `3`: Servo abnormality
  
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

- **Return value:** 
  - `1`: complete

#### `set_free_mode()`

- **function:** set to free mode
  
- **Parameters:**
  - `1`: open free mode
  - `0`: close free mode

- **Return value:** 
  - `1`: complete

#### `is_free_mode()`

- **function:** Check if it is free mode

- **Return value:** 
  - `1`: free mode
  - `0`: on-free mode

#### `focus_all_servos()`

- **Function:** All servos are powered on

- **Return value:**
- `1`: complete

#### `set_vision_mode()`

- **Function:** Set the vision tracking mode, limit the posture flipping of send_coords in refresh mode. (Applicable only to vision tracking function)

- **Parameter:**
  - `1`: open
  - `0`: close

- **Return value:**
  - `1`: complete

### 3.MDI Mode and Operation

#### `get_angles()`

- **function:** get the degree of all joints
- **Return value**: `list  `a float list of all degree

#### `get_angles_plan()`

- **Function:** Get the planned angles of all joints

- **Return value**: `list` List of floating points of all degrees

#### `send_angle(id, degree, speed)`

- **function:** send one degree of joint to robot arm
- **Parameters:**
  - `id`: Joint id(`genre.Angle`), range int 1-6
  - `degree`: degree value(`float`)
    | Joint Id | range |
    | ---- | ---- |
    | 1 | -168 ~ 168 |
    | 2 | -135 ~ 135 |
    | 3 | -150 ~ 150 |
    | 4 | -145 ~ 145 |
    | 5 | -155 ~ 160 |
    | 6 | -180 ~ 180 |

  - `speed`：the speed and range of the robotic arm's movement 1~100
- **Return value:** 
  - `1`: complete

#### `send_angles(angles, speed)`

- **function：** Send all angles to all joints of the robotic arm
- **Parameters:**
  - `angles`: a list of degree value(`List[float]`), length 6
  - `speed`: (`int`) 1 ~ 100
- **Return value:** 
  - `1`: complete

#### `get_radians()`

- **Function:** Read the current angles of all six joints in radians.
- **Return value:** A list of radians (`List[float]`) in joint order from 1 to 6, rounded to three decimal places.

#### `send_radians(radians, speed, _async=False)`

- **Function:** Move all six joints to target angles specified in radians.
- **Parameters:**
  - `radians` (`List[float]`): Six target angles in radians, ordered from joint 1 to joint 6.
  - `speed` (`int`): Movement speed from 1 to 100.
  - `_async` (`bool`): Set to `True` to send asynchronously. Defaults to `False`.
- **Return value:** Same as `send_angles()` by default. Returns `None` when sent asynchronously.

#### `go_home()`

- **Function:** Move all six joints to 0° at speed `10`.
- **Usage:** Call `go_home()` on the serial class `MyCobot280`. On `MyCobot280Socket`, use `go_home(_async=False)` and set `_async` to `True` for asynchronous operation.
- **Return value:** Same as `send_angles()` by default. Returns `None` when sent asynchronously.

#### `get_coords(angles=None)`

- **Function:** Retrieves the robotic arm's coordinates relative to a reference frame; supports calculating coordinates based on provided joint angle values.
- **Parameters:**
  - `angles`: A list of angles (`List[float]`) with a length of 6.
- **Return value:** a float list of coord:[x, y, z, rx, ry, rz]

#### `get_coords_plan()`

- **Function:** Get the planned coordinates of the robot arm from the reference-based coordinate system
- **Return value:** List of floating point coordinates: [x, y, z, rx, ry, rz]

#### `send_coord(id, coord, speed)`

- **function:** send one coord to robot arm
- **Parameters:**
  - `id`:send one coord to robot arm, 1-6 corresponds to [x, y, z, rx, ry, rz]
  - `coord`: coord value(`float`)
    | Coord Id | range |
    | ---- | ---- |
    | x | -293 ~ 293 |
    | y | -293 ~ 293 |
    | z | -128 ~ 434 |
    | rx | -180 ~ 180 |
    | ry | -180 ~ 180 |
    | rz | -180 ~ 180 |
  - `speed`: (`int`) 1-100
- **Return value:** 
  - `1`: complete

#### `send_coords(coords, speed, mode)`

- **function:**: Send overall coordinates and posture to move the head of the robotic arm from its original point to your specified point
- **Parameters:**
  - coords: ： a list of coords value `[x,y,z,rx,ry,rz]`,length6
  - speed`(int)`: 1 ~ 100
  - mode: `(int)` 0 - angluar, 1 - linear
- **Return value:** 
  - `1`: complete

#### `wait(t)`

- **Function:** Pause the calling Python thread for the specified time. This method neither pauses robot motion nor checks whether the robot has reached its target.
- **Parameter:** `t` (`int` or `float`) is the number of seconds to wait. It must be zero or greater.
- **Return value:** The current robot instance (`self`) for method chaining.

#### `pause()`

- **function:** Control the instruction to pause the core and stop all movement instructions
- **Return value**:
  - `1` - stopped
  - `0` - not stop
  - `-1` - error

#### `sync_send_angles(angles, speed, timeout=15)`

- **function：** Send the angle in synchronous state and return when the target point is reached
- **Parameters:**
  - `angles`: a list of degree value(`List[float]`), length 6
  - `speed`: (`int`) 1 ~ 100
  - `timeout`: default 15 s
- **Return value:**
  - `1` - complete

#### `sync_send_coords(coords, speed, mode=0, timeout=15)`

- **function：** Send the coord in synchronous state and return when the target point is reached
- **Parameters:**
  - `coords`: a list of coord value(`List[float]`), length 6
  - `speed`: (`int`) 1 ~ 100
  - `mode`: (`int`) 0 - angular（default）, 1 - linear
  - `timeout`: default 15 s
- **Return value:**
  - `1` - complete

#### `get_angles_coords()`

- **function：** Get joint angles and coordinates

- **Return value:** A list with a length of 12. The first six digits are angle information, and the last six digits are coordinate information. 

#### `is_paused()`

- **function:** Check if the program has paused the move command
- **Return value:**
  - `1` - paused
  - `0` - not paused
  - `-1` - error

#### `resume()`

- **function:** resume the robot movement and complete the previous command
- **Return value:**
  - `1` - complete

#### `stop()`

- **function:** stop all movements of robot
- **Return value**:
  - `1` - stopped
  - `0` - not stop
  - `-1` - error

#### `is_in_position(data, flag)`

- **function** : judge whether in the position.
- **Parameters:**
  - data: Provide a set of data that can be angles or coordinate values. If the input angle length range is 6, and if the input coordinate value length range is 6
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

#### `angles_to_coords(angles)`

- **Function** : Convert angles to coordinates.
- **Parameters:**
  - `angles`: `list` List of floating points for all angles.
- **Return value**: `list` List of floating points for all coordinates.

#### `solve_inv_kinematics(target_coords, current_angles)`

- **Function** : Convert coordinates to angles.
- **Parameters:**
  - `target_coords`: `list` List of floating points for all coordinates.
  - `current_angles`: `list` List of floating points for all angles, current angles of the robot
- **Return value**: `list` List of floating points for all angles.

#### `drag_start_record()`

- **Function** : Start trajectory recording.

- **Return value**: `int` Recording queue length.

#### `drag_end_record()`

- **Function** : End trajectory recording.

- **Return value**: `int` Recording queue length.

#### `drag_get_record_data()`

- **Function** : Get the recorded trajectory. This interface can be used with the `drag_get_record_len` interface. If the queue length is 0, it returns -1.

- **Return value**: `list` List of potential values ​​(encoder values) and motion speeds of each joint. eg: `[[J1_encoder,J2_encoder,J3_encoder,J4_encoder, J5_encoder, J6_encoder],[J1_run_speed, J2_run_speed, J3_run_speed, J4_run_speed, J5_run_speed, J6_run_speed]]`

#### `drag_get_record_len()`

- **Function** : Get the total number of recording points.

- **Return value**: `int` Recording queue length.

#### `drag_clear_record_data()`

- **Function** : Clear the recording track.

- **Return value**: `int` Recording queue length.

### 4. JOG Mode and Operation

#### `jog_angle(joint_id, direction, speed)`

- **function:** jog control angle
- **Parameters**:
  - `joint_id`: Represents the joints of the robotic arm, represented by joint IDs ranging from 1 to 6
  - `direction(int)`: To control the direction of movement of the robotic arm, input `0` as negative value movement and input `1` as positive value movement
  - `speed`: 1 ~ 100
- **Return value:**
  - `1`: complete

#### `jog_coord(coord_id, direction, speed)`

- **function:** jog control coord.
- **Parameters:**
  - `coord_id`: (`int`) Coordinate range of the robotic arm: 1~6
  - `direction`: (`int`) To control the direction of machine arm movement, `0` - negative value movement, `1` - positive value movement
  - `speed`: 1 ~ 100
- **Return value:**
  - `1`: complete

#### `jog_rpy(end_direction, direction, speed)`

- **function:** Rotate the end around a fixed axis in the base coordinate system
- **Parameters:**
  - `end_direction`: (`int`) Roll, Pitch, Yaw (1-3)
  - `direction`: (`int`) To control the direction of machine arm movement, `1` - forward rotation, `0` - reverse rotation
  - `speed`: (`int`) 1 ~ 100
- **Return value:**
  - `1`: complete

#### `jog_increment_angle(joint_id, increment, speed)`

- **function:** Angle step, single joint angle increment control
- **Parameters**:
  - `joint_id`: 1-6
  - `increment`: Incremental movement based on the current position angle
  - `speed`: 1 ~ 100
- **Return value:**
  - `1`: completed

#### `jog_increment_coord(id, increment, speed)`

- **function:** Coord step, single coord increment control
- **Parameters**:
  - `id`: axis 1-6
  - `increment`: Incremental movement based on the current position coord
  - `speed`: 1 ~ 100
- **Return value:**
  - `1`: completed

#### `set_encoder(joint_id, encoder, speed)`

- **function**: Set a single joint rotation to the specified potential value

- **Parameters**

  - `joint_id`: (`int`) 1-6
  - `encoder`: 0 ~ 4096
  - `speed`: 1 ~ 100
- **Return value:**
  - `1`: complete

#### `get_encoder(joint_id)`

- **function**: Set a single joint rotation to the specified potential value

- **Parameters**

  - `joint_id`: (`int`) 1-6 or 7 - gripper

- **Return value:** (`int`) Joint potential value

#### `set_encoders(encoders, speed)`

- **function**: Set the six joints of the manipulator to execute synchronously to the specified position.

- **Parameters**

  - `joint_id`: (`int`) 1-6
  - `encoder`: 0 ~ 4096
  - `speed`: 1 ~ 100
- **Return value:**
  - `1`: complete

#### `get_encoders()`

- **function**: Get the six joints of the manipulator.

- **Return value:** (`list`) the list of encoders

### 5. Running status and Settings

#### `get_joint_min_angle(joint_id)`

- **function:** Gets the minimum movement angle of the specified joint
- **Parameters:**
  - ` joint_id` : Enter joint ID (range 1-6)
- **Return value**：`float` Angle value

#### `get_joint_max_angle(joint_id)`

- **function:** Gets the maximum movement angle of the specified joint
- **Parameters:**
  - ` joint_id` : Enter joint ID (range 1-6)
- **Return value:** `float` Angle value

#### `set_joint_min(id, angle)`

- **function:** Set minimum joint angle limit
- **Parameters:**
  - `id` : Enter joint ID (range 1-6)
  - `angle`: Refer to the limit information of the corresponding joint in the [send_angle()](#send_angleid-degree-speed) interface, which must not be less than the minimum value
- **Return value:**
  - `1`: complete

#### `set_joint_max(id, angle)`

- **function:** Set maximum joint angle limit
- **Parameters:**
  - `id` : Enter joint ID (range 1-6)
  - `angle`: Refer to the limit information of the corresponding joint in the [send_angle()](#send_angleid-degree-speed) interface, which must not be greater than the maximum value
- **Return value:**
  - `1`: complete
  
### 6. Joint motor control

#### `is_servo_enable(servo_id)`

- **function:** Detecting joint connection status
- **Parameters:** `servo id` 1-6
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
  - `servo_id`: 1 - 6
- **Return value:**
  - `1`: complete

#### `release_servo(servo_id)`

- **function:** Set the specified joint torque output to turn off
- **Parameters**:
  - `servo_id`: 1 ~ 6
- **Return value:**
  - `1`: release successful
  - `0`: release failed
  - `-1`: error

#### `focus_servo(servo_id)`

- **function**: Set the specified joint torque output to turn on
- **Parameters**: `servo_id`: 1 ~ 6
- **Return value:**
  - `1`: focus successful
  - `0`: focus failed
  - `-1`: error

#### `set_servo_data(servo_id, data_id,  value, mode=None）`

- **function:** Set the data parameters of the specified address of the steering gear
- **Parameters**：
  - `servo_id`: (`int`) joint id 1 - 6
  - `data_id`: (`int`) Data address
  - `value`: (`int`) 0 - 4096
  - `mode`: 0 - indicates that value is one byte(default), 1 - 1 represents a value of two bytes.
- **Return value:** 
  - `1`: complete

#### `get_servo_data(servo_id, data_id, mode=None）`

- **function:** Read the data parameter of the specified address of the steering gear.
- **Parameters**：
  - `servo_id`: (`int`) joint id 1 - 6
  - `data_id`: (`int`) Data address
  - `mode`: 0 - indicates that value is one byte(default), 1 - 1 represents a value of two bytes.
- **Return value:** 0 ~ 4096

#### `joint_brake(joint_id）`

- **function:** Make it stop when the joint is in motion, and the buffer distance is positively related to the existing speed
- **Parameters**：
  - `joint_id`: (`int`) joint id 1 - 6

- **Return value:**
  - `1`: complete

### 7. 9g Servo

#### `move_round()`

- **function**：Drive the 9g steering gear clockwise for one revolution
- **Return value**：
  - `1`: complete

#### `set_four_pieces_zero()`

- **function**：Set the zero position of the four-piece motor
- **Return value**：
  - `1`: success
  - `0`: failed

### 8. Servo state value

#### `get_servo_speeds()`

- **function**：Get the movement speed of all joints
- **Return value**： A list unit step/s

#### `get_servo_voltages()`

- **function**：Get joint voltages
- **Return value**： A list volts < 24 V

#### `get_servo_status()`

- **function**：Get the movement status of all joints
- **Return value**： A list,[voltage, sensor, temperature, current, angle, overload], a value of `0` means no error, a value of `1` indicates an error

#### `get_servo_temps()`

- **function**：Get joint temperature
- **Return value**： A list unit ℃

#### `backup_servo_params(servo_id)`

- **Function**: Backs up servo parameters. Requires firmware version 7.4.0 or higher. (Confirms the use of existing parameters.)
- **Parameters**:

  - `servo_id (int)`: Servo ID; range: 1 ~ 6; 254 - all servos.

- **Return Value**:
  - `1`: Complete.

#### `restore_servo_params(servo_id)`

- **Function**: Restores servo parameters. Requires firmware version 7.4.0 or higher. (Effective only if a parameter backup has previously been performed.)
- **Parameters**:

  - `servo_id (int)`: Servo ID; range: 1 ~ 6; 254 - all servos.

- **Return Value**:
  - `1`: Complete.

### 9. Robotic arm end IO control

#### `set_color(r, g, b)`

- **function**: Set the color of the end light of the robotic arm

- **Parameters**:

  - `r (int)`: 0 ~ 255

  - `g (int)`: 0 ~ 255

  - `b (int)`: 0 ~ 255
- **Return value**：
  - `1`: complete
  
#### `set_digital_output(pin_no, pin_signal)`

- **function:** set IO statue
- **Parameters**
  - `pin_no` (int): Pin number, 23 / 33
  - `pin_signal` (int): 0 / 1
- **Return value**：
  - `1`: complete

#### `get_digital_input(pin_no)`

- **function:** read IO statue
- **Parameters**: `pin_no` (int) ，19 / 22
- **Return value**: signal

#### `set_pin_mode(pin_no, pin_mode)`

- **function:** Set the state mode of the specified pin in atom.
- **Parameters**
  - `pin_no` (int): Pin number
  - `pin_mode` (int): 0 - input, 1 - output, 2 - input_pullup
- **Return value**：
  - `1`: complete

### 10. Robotic arm end gripper control

#### `set_gripper_state(flag, speed, _type_1=None)`

- **function**: Adaptive gripper enable

- **Parameters**:

  - `flag (int) `: 0 - open 1 - close, 254 - release

  - `speed (int)`: 0 ~ 100

  - `_type_1 (int)`:

    - `1` : Adaptive gripper (default state is 1)

    - `2` : A nimble hand with 5 fingers

    - `3` : Parallel gripper

    - `4` : Flexible gripper
- **Return value**：
  - `1`: complete

#### `set_gripper_value(gripper_value, speed, gripper_type=None, is_torque=None)`

- **function**: Set the gripper value

- **Parameters**:

  - `gripper_value (int) `: 0 ~ 100

  - `speed (int)`: 0 ~ 100

  - `gripper_type (int)`:

    - `1` : Adaptive gripper (default state is 1)

    - `2` : A nimble hand with 5 fingers

    - `3` : Parallel gripper

    - `4` : Flexible gripper
  - `is_torque (int)`: Indicates whether the gripper is of a force-controlled type. This parameter can be omitted if no type specification is provided. (**Note: This parameter is supported only when the end-effector Atom firmware version is ≥ 6.5**)
    - `0`: Non-force-controlled gripper
    - `1`: Force-controlled gripper
- **Return value**：
  - `1`: complete

#### `gripper_stop()`

- **Function**: Stop gripper movement
- **Return value**:
  - `1`: Completed

#### `set_gripper_calibration()`

- **function**: Set the current position of the gripper to zero
- **Return value**：
  - `1`: complete

#### `is_gripper_moving()`

- **function**: Judge whether the gripper is moving or not
- **Return value**：
  - `0`: not moving
  - `1`: is moving
  - `-1`: error data

#### `get_gripper_value()`

- **function**: Get the value of gripper
- **Parameters**:
  - `gripper_type`: (int) default 1
    - 1: Adaptive gripper
    - 3: Parallel gripper
    - 4: Flexible gripper
- **Return value**：gripper value (int)
  
#### `set_pwm_output(channel, frequency, pin_val)`

- **function**: PWM control
- **Parameters**:
  - `channel` : (int): IO number.
  - `frequency`: (int): clock frequency
  - `pin_val`: (int) Duty cycle 0 ~ 256; 128 means 50%
- **Return value**：
  - `1`: complete

#### `is_torque_gripper()`

- **Function:** Read the gripper firmware version to determine whether the gripper supports force control.
- **Return value:**
  - `1`: Force-controlled gripper (major version 3, minor version 40 or higher).
  - `0`: Gripper without force control (major version 3, minor version 0 through 10).
  - `-1`: Unknown gripper type or failed firmware version read.

#### `set_HTS_gripper_torque(torque)`

- **function**: Set new adaptive gripper torque
- **Parameters**: 
  - `torque`: (int): 150 ~ 980
- **Return value**:
  - `0`: Set failed
  - `1`: Set successful

#### `get_HTS_gripper_torque()`

- **function**: Get gripper torque
- **Return value**:  (int) 150 ~ 980

#### `get_gripper_protect_current()`

- **function**: Get the gripper protection current
- **Return value**:  (int) 1 ~ 500

#### `set_gripper_protect_current(current)`

- **function**: Set the gripper protection current
- **Parameters**: 
  - `current`: (int): 1 ~ 500
- **Return value**:
  - `1`: complete

#### `init_gripper()`

- **function**: Initialize gripper
- **Return value**: 
  - `1`: complete

### 11. Set bottom IO input/output status

For serial `MyCobot280` and `MyCobot280Socket`, A0-A3 succeed with `[pin_no, value]` and return `-1` on no reply or reply mismatch. The UNO Q Bridge path with `unoq_bridge=True` is not synced yet and still uses the old return values.

**UNO R4 WiFi** accepts integer pins 2–19 for all four APIs below. All support both input and output. Pins 14–19 map to A0–A5 on top connector group 5 and use digital levels. Pins 0 and 1 are reserved for the Atom serial link. At power-on, pins 2 and 5 are outputs driven high. All other usable pins report mode `0xFF` (255). Call `set_basic_io_mode(pin_no, 0)` before reading or `set_basic_io_mode(pin_no, 1)` before writing. A mode mismatch produces no reply and returns `-1`. With `uno_r4=True`, pins outside 2–19, invalid modes and invalid levels raise `MyCobot280DataException` before transmission.

The pin lists and power-on table below apply to the **280 M5**.

On the 280 M5, pins `1` and `3` can be used as GPIO only during WiFi or Bluetooth communication. Keep the Type-C cable disconnected while using these pins as GPIO. At power-on, neither pin has a GPIO mode or a default logic level. The Type-C serial port is restored when you exit WiFi or Bluetooth mode.

#### `set_basic_output(pin_no, pin_signal)`

- **function**：Set Base IO Output. The pin must already be in output mode.
- **Parameters**：
  - `pin_no` (`int`): `1, 2, 3, 5, 19, 21, 22, 26`. Pins `35` and `36` cannot be outputs.
  - `pin_signal` (`int`): 0 - low. 1 - high
- **Return value:**
  - Success: `[pin_no, pin_signal]`
  - Failure: `-1`

#### `get_basic_input(pin_no)`

- **function:** Read base IO input. The pin must already be in input mode.
- **Parameters:**
  - `pin_no` (`int`): `1, 2, 3, 5, 19, 21, 22, 26, 35, 36`
- **Return value:**
  - Success: `[pin_no, pin_signal]`, where `pin_signal` is `0` for low and `1` for high
  - Failure: `-1`

#### `set_basic_io_mode(pin_no, pin_mode)`

- **function:** Set base IO pin mode.
- **Parameters:**
  - `pin_no` (`int`): `1, 2, 3, 5, 19, 21, 22, 26, 35, 36` when `pin_mode=0`; `1, 2, 3, 5, 19, 21, 22, 26` when `pin_mode=1`
  - `pin_mode` (`int`): `0` input, `1` output. Pins `35` and `36` can only be inputs.
- **Return value:**
  - Success: `[pin_no, pin_mode]`
  - Failure: `-1`

#### `get_basic_io_mode(pin_no)`

- **function:** Read base IO pin mode.
- **Parameters:**
  - `pin_no` (`int`): `1, 2, 3, 5, 19, 21, 22, 26, 35, 36`
- **Return value:**
  - Success: `[pin_no, pin_mode]`
  - Failure: `-1`

| `pin_mode` | Meaning | Pins in this mode at power-on |
| --- | --- | --- |
| `0` | Input | `35`, `36` |
| `1` | Output | `2`, `5` |
| `0xFF` (`255`) | GPIO mode has not been set since power-on | `1`, `3`, `19`, `21`, `22`, `26` |

### 12. Base general I2C

These APIs apply only to the 280 M5, and are available on serial `MyCobot280` and `MyCobot280Socket`. SDA=`GPIO21`, SCL=`GPIO22`. Power-on default remains TOF. Calling `C4`, `C0`, or GPIO commands for pins 21/22 occupies this pair. The host waits `300 ms` and does not retry on timeout.

#### `get_i2c_data(addr, reg, data_len)`

- **function:** Read data from a base I2C device.
- **Parameters:**
  - `addr` (`int`): 7-bit address, `0x00 ~ 0x7D`
  - `reg` (`int`): register address. `0xFFFF` means no register write. `reg <= 0xFF` uses an 8-bit register, otherwise a 16-bit register
  - `data_len` (`int`): number of bytes to read, `1 ~ 32` (`0x01 ~ 0x20`)
- **Return value:**
  - Success: `list`, for example `[0x12, 0x34]`
  - Failure: `1` no slave ACK, `2` timeout, `3` invalid parameter
  - Missing or invalid reply: `-1`

#### `set_i2c_data(addr, reg, data)`

- **function:** Write data to a base I2C device.
- **Parameters:**
  - `addr` (`int`): 7-bit address, `0x00 ~ 0x7D`
  - `reg` (`int`): register address. `0xFFFF` means no register write
  - `data` (`list`): list of `1 ~ 32` bytes (`0x01 ~ 0x20`), each in the range `0 ~ 255`
- **Return value:**
  - Success: `1`
  - Device error: `[0, 1]` no slave ACK, `[0, 2]` timeout, `[0, 3]` invalid parameter
  - Missing or invalid reply: `-1`

#### Verified base I2C modules

The following modules have been tested with `get_i2c_data()` and `set_i2c_data()`. On success, `get_i2c_data()` returns raw bytes. Convert them to physical units in your application.

- Ultrasonic-I2C
- Joystick2, including axes, button, and RGB LED
- ToF Ranging Unit (VL53L0X)
- RFID2
- ENV-IV (SHT40 + BMP280)
- 1-to-3 HUB

Notes:

- The host waits `300 ms` for each I2C transfer and does not retry on timeout. This covers only the bus reply. Sensor measurement time, such as ultrasonic ranging, SHT40 conversion, and BMP280 forced measurement, must be waited in the application.
- Use `write_ret == 1` to check whether `set_i2c_data()` succeeded. In a device error reply, the first byte of `[0, error_code]` indicates that the write failed.
- `reg=0xFFFF` means this transfer has no register address.
- Calling the generic I2C APIs occupies `GPIO21` / `GPIO22`. After testing, `get_tof_distance()` can return the bus to the onboard TOF.
- Let only one flow occupy the bus at a time. Replace the serial port in the examples with the actual port. Socket use is the same; create a `MyCobot280Socket` instance instead.
- The examples below assume you have already created `mc`. Check that `get_i2c_data()` returned a `list` before processing the data.

```python
from pymycobot import MyCobot280
import time

mc = MyCobot280("COM3")
```

| Module | Address | Read notes | Application conversion |
|---|---|---|---|
| Ultrasonic-I2C | `0x57` | Write `[0x01]`, wait `100~120 ms`, then read 3 bytes | 24-bit micrometer value `/ 1000` gives mm |
| Joystick2 | `0x63` | Read 4 bytes from `0x00`, 1 byte from `0x20`; write RGB to `0x30` | X/Y little-endian; button `0` pressed; LED bytes are `BB GG RR` |
| ToF Ranging Unit | `0x29` | Initialize VL53L0X first, then take one ranging | Distance is in mm when `status == 11` |
| RFID2 | `0x28` | Initialize, poll, anticollision, then read FIFO | First 4 bytes are UID, 5th byte is BCC |
| ENV-IV SHT40 | `0x44` | Write `0xFD`, wait about `10 ms`, then read 6 bytes | Temperature °C, humidity %RH |
| ENV-IV BMP280 | `0x76` | Read ID and calibration, forced measurement, then read | Pressure hPa; also reports its own temperature |
| 1-to-3 HUB | none | Three ports in parallel, no address of its own | Access each sensor at its original address |

Devices with the same address cannot share the HUB or the same base I2C bus. For example, ToF Ranging Unit is `0x29`, and the onboard TOF may also be `0x29`.

##### Ultrasonic-I2C

Address `0x57`, no register access. Write `[0x01]` to start one ranging, then wait `100~120 ms`. An immediate read fails, commonly with `1`. After reading 3 bytes, convert the 24-bit micrometer value to millimeters.

```python
write_ret = mc.set_i2c_data(0x57, 0xFFFF, [0x01])
if write_ret != 1:
    print("failed", write_ret)
else:
    time.sleep(0.12)
    data = mc.get_i2c_data(0x57, 0xFFFF, 3)
    if isinstance(data, list) and len(data) == 3:
        distance_mm = ((data[0] << 16) | (data[1] << 8) | data[2]) / 1000
        print(distance_mm)
    else:
        print("failed", data)
```

##### Joystick2

Address `0x63`.

- Register `0x00` reads 4 bytes: X and Y are 16-bit little-endian values in `0~65535`.
- Register `0x20` reads 1 byte: `0` pressed, `1` released.
- Register `0x30` writes RGB. Write 3 bytes in `BB GG RR` order. Red `[0, 0, 255]`, green `[0, 255, 0]`, blue `[255, 0, 0]`.

```python
xy = mc.get_i2c_data(0x63, 0x00, 4)
btn = mc.get_i2c_data(0x63, 0x20, 1)
if isinstance(xy, list) and len(xy) == 4:
    x = xy[0] | (xy[1] << 8)
    y = xy[2] | (xy[3] << 8)
    print(x, y)
else:
    print("failed", xy)
if isinstance(btn, list) and len(btn) == 1:
    print("pressed" if btn[0] == 0 else "released")
else:
    print("failed", btn)

rgb_bgr = [0x00, 0x00, 0xFF]  # red, BB GG RR
write_ret = mc.set_i2c_data(0x63, 0x30, rgb_bgr)
rgb_read = mc.get_i2c_data(0x63, 0x30, 3)
if write_ret == 1 and rgb_read == rgb_bgr:
    print(rgb_read)
else:
    print("failed", write_ret, rgb_read)
```

The visible LED color may not match the name. All zeros may not look fully off. This document records protocol write values and does not use visible color as a pass condition. After a write, read back 3 bytes and confirm they match.

##### ToF Ranging Unit

The chip is VL53L0X, address `0x29`. A valid distance cannot be read directly after power-on; initialization is required first. Chip ID register `0xC0` is expected to return `[238]`, that is `0xEE`. The range is about `3~200 cm`.

Read 12 bytes from result register `0x14`:

- `status = (raw[0] & 0x78) >> 3`
- `distance_mm = (raw[10] << 8) | raw[11]`
- `status == 11` means ranging is complete and valid
- `status == 9`, or distance `8190` / `8191`, means this ranging is invalid. This is not an I2C failure. It is common when there is no valid target in view.

The following initialization and single ranging flow passed on hardware.

```python
TOF_ADDR = 0x29

def tof_read(reg, n):
    data = mc.get_i2c_data(TOF_ADDR, reg, n)
    if not isinstance(data, list) or len(data) != n:
        raise RuntimeError("ToF read 0x{:02X} failed: {}".format(reg, data))
    return data

def tof_write(reg, payload):
    ret = mc.set_i2c_data(TOF_ADDR, reg, payload)
    if ret != 1:
        raise RuntimeError("ToF write 0x{:02X} failed: {}".format(reg, ret))

def tof_write_u8(reg, value):
    tof_write(reg, [value])

def tof_write_seq(seq):
    for reg, value in seq:
        tof_write_u8(reg, value)

def tof_wait_interrupt():
    status = tof_read(0x13, 1)[0]
    for _ in range(100):
        if (status & 0x07) != 0:
            return status
        time.sleep(0.02)
        status = tof_read(0x13, 1)[0]
    raise RuntimeError("ToF interrupt timeout: {}".format(status))

def tof_init():
    chip_id = tof_read(0xC0, 1)
    if chip_id != [0xEE]:
        raise RuntimeError("ToF chip id unexpected: {}".format(chip_id))
    tof_write_u8(0xBF, 0x00)
    time.sleep(0.001)
    tof_write_u8(0xBF, 0x01)
    time.sleep(0.001)
    tof_write_u8(0x89, tof_read(0x89, 1)[0])
    tof_write_seq([(0x88, 0x00), (0x80, 0x01), (0xFF, 0x01), (0x00, 0x00)])
    tof_write_u8(0x91, tof_read(0x91, 1)[0])
    tof_write_seq([(0x00, 0x01), (0xFF, 0x00), (0x80, 0x00)])
    tof_write_u8(0x60, tof_read(0x60, 1)[0])
    tof_write_seq([
        (0xFF, 0x01), (0x00, 0x00), (0xFF, 0x00), (0x09, 0x00), (0x10, 0x00), (0x11, 0x00),
        (0x24, 0x01), (0x25, 0xFF), (0x75, 0x00), (0xFF, 0x01), (0x4E, 0x2C), (0x48, 0x00),
        (0x30, 0x20), (0xFF, 0x00), (0x30, 0x09), (0x54, 0x00), (0x31, 0x04), (0x32, 0x03),
        (0x40, 0x83), (0x46, 0x25), (0x60, 0x00), (0x27, 0x00), (0x50, 0x06), (0x51, 0x00),
        (0x52, 0x96), (0x56, 0x08), (0x57, 0x30), (0x61, 0x00), (0x62, 0x00), (0x64, 0x00),
        (0x65, 0x00), (0x66, 0xA0), (0xFF, 0x01), (0x22, 0x32), (0x47, 0x14), (0x49, 0xFF),
        (0x4A, 0x00), (0xFF, 0x00), (0x7A, 0x0A), (0x7B, 0x00), (0x78, 0x21), (0xFF, 0x01),
        (0x23, 0x34), (0x42, 0x00), (0x44, 0xFF), (0x45, 0x26), (0x46, 0x05), (0x40, 0x40),
        (0x0E, 0x06), (0x20, 0x1A), (0x43, 0x40), (0xFF, 0x00), (0x34, 0x03), (0x35, 0x44),
        (0xFF, 0x01), (0x31, 0x04), (0x4B, 0x09), (0x4C, 0x05), (0x4D, 0x04), (0xFF, 0x00),
        (0x44, 0x00), (0x45, 0x20), (0x47, 0x08), (0x48, 0x28), (0x67, 0x00), (0x70, 0x04),
        (0x71, 0x01), (0x72, 0xFE), (0x76, 0x00), (0x77, 0x00), (0xFF, 0x01), (0x0D, 0x01),
        (0xFF, 0x00), (0x80, 0x01), (0x01, 0xF8), (0xFF, 0x01), (0x8E, 0x01), (0x00, 0x01),
        (0xFF, 0x00), (0x80, 0x00),
    ])
    tof_write_u8(0x0A, 0x04)
    tof_write_u8(0x84, tof_read(0x84, 1)[0])
    tof_write_seq([(0x0B, 0x01), (0x01, 0xE8), (0x01, 0x01), (0x00, 0x41)])
    tof_wait_interrupt()
    tof_write_seq([(0x0B, 0x01), (0x00, 0x00), (0x01, 0x02), (0x00, 0x01)])
    tof_wait_interrupt()
    tof_write_seq([(0x0B, 0x01), (0x00, 0x00), (0x01, 0xE8), (0x80, 0x01), (0xFF, 0x01), (0x00, 0x00)])
    tof_write_u8(0x91, tof_read(0x91, 1)[0])
    tof_write_seq([(0x00, 0x01), (0xFF, 0x00), (0x80, 0x00)])
    tof_write(0x44, [0x00, 0x0C])
    tof_write_seq([(0x57, 0x50), (0x56, 0x08), (0x50, 0x08)])
    tof_write(0x51, [0x00, 0x73])
    tof_write_seq([
        (0x46, 0x1C), (0x48, 0x48), (0x47, 0x08), (0x32, 0x03), (0x30, 0x07),
        (0xFF, 0x01), (0x30, 0x20), (0xFF, 0x00), (0x70, 0x06),
    ])
    tof_write(0x71, [0x01, 0xD3])
    tof_write(0x04, [0x00, 0x00, 0x00, 0x21])

def tof_read_distance():
    tof_write_seq([(0x80, 0x01), (0xFF, 0x01), (0x00, 0x00)])
    tof_write_u8(0x91, tof_read(0x91, 1)[0])
    tof_write_seq([(0x00, 0x01), (0xFF, 0x00), (0x80, 0x00), (0x00, 0x01)])

    start = tof_read(0x00, 1)[0]
    for _ in range(100):
        if (start & 0x01) == 0:
            break
        time.sleep(0.02)
        start = tof_read(0x00, 1)[0]
    else:
        raise RuntimeError("ToF range start timeout: {}".format(start))

    tof_wait_interrupt()
    raw = tof_read(0x14, 12)
    tof_write_u8(0x0B, 0x01)
    status = (raw[0] & 0x78) >> 3
    distance_mm = (raw[10] << 8) | raw[11]
    return status, distance_mm, raw

tof_init()
status, distance_mm, raw = tof_read_distance()
if status == 11:
    print(distance_mm)
else:
    print("failed", status, distance_mm)
```

##### RFID2

The chip is WS1850S, address `0x28`. Register access is compatible with MFRC522. Version register `0x37` is expected to return `[21]`, that is `0x15`. Do not use the old RC522 values `0x91` / `0x92` to decide whether the module is online.

Card read flow: soft reset and initialize, send WUPA `0x52` first, then REQA `0x26` if that fails, then anticollision `0x93 0x20`, and finally read 5 bytes from FIFO `0x09`. The first 4 bytes are the UID, and the 5th byte is BCC. The card needs to be within about `20 mm`.

If no card is present, polling fails because of a timer timeout. The version register can still return `[21]`. This means the module is online, but no card was found this time. Consecutive FIFO reads and writes stay on register `0x09`.

```python
RFID_ADDR = 0x28

def rfid_write_reg(reg, value):
    ret = mc.set_i2c_data(RFID_ADDR, reg, [value])
    if ret != 1:
        raise RuntimeError("RFID write 0x{:02X} failed: {}".format(reg, ret))

def rfid_read_reg(reg):
    data = mc.get_i2c_data(RFID_ADDR, reg, 1)
    if not isinstance(data, list) or len(data) != 1:
        raise RuntimeError("RFID read 0x{:02X} failed: {}".format(reg, data))
    return data[0]

def rfid_poll_irq():
    irq = 0
    for _ in range(100):
        irq = rfid_read_reg(0x04)
        if (irq & 0x01) != 0:
            return False, irq
        if (irq & 0x30) != 0:
            return True, irq
        time.sleep(0.01)
    return False, irq

def rfid_transceive(fifo, bits):
    rfid_write_reg(0x01, 0x00)
    rfid_write_reg(0x04, 0x7F)
    rfid_read_reg(0x0A)
    rfid_write_reg(0x0A, 0x80)
    ret = mc.set_i2c_data(RFID_ADDR, 0x09, fifo)
    if ret != 1:
        raise RuntimeError("RFID FIFO write failed: {}".format(ret))
    rfid_write_reg(0x0D, bits & 0x07)
    rfid_write_reg(0x01, 0x0C)
    rfid_write_reg(0x0D, (bits & 0x07) | 0x80)
    return rfid_poll_irq()

def rfid_init():
    rfid_write_reg(0x01, 0x0F)
    time.sleep(0.05)
    cmd = 0
    for _ in range(100):
        cmd = rfid_read_reg(0x01)
        if (cmd & 0x10) == 0:
            break
        time.sleep(0.01)
    else:
        raise RuntimeError("RFID reset timeout: {}".format(cmd))

    rfid_write_reg(0x2A, 0x80)
    rfid_write_reg(0x2B, 0xA9)
    rfid_write_reg(0x2C, 0x03)
    rfid_write_reg(0x2D, 0xE8)
    rfid_write_reg(0x15, 0x40)
    rfid_write_reg(0x11, 0x3D)
    tx = rfid_read_reg(0x14)
    rfid_write_reg(0x14, (tx | 0x03) & 0xFF)
    coll = rfid_read_reg(0x0E)
    rfid_write_reg(0x0E, coll | 0x80)

version = mc.get_i2c_data(RFID_ADDR, 0x37, 1)
if not isinstance(version, list) or version != [0x15]:
    print("failed", version)
else:
    rfid_init()
    wupa_ok, _ = rfid_transceive([0x52], 7)
    if not wupa_ok:
        reqa_ok, _ = rfid_transceive([0x26], 7)
        if not reqa_ok:
            print("no card")
            raise SystemExit(0)

    anticoll_ok, _ = rfid_transceive([0x93, 0x20], 0)
    if not anticoll_ok:
        print("anticollision failed")
        raise SystemExit(0)

    uid = mc.get_i2c_data(RFID_ADDR, 0x09, 5)
    if isinstance(uid, list) and len(uid) == 5:
        bcc_ok = uid[4] == (uid[0] ^ uid[1] ^ uid[2] ^ uid[3])
        print("".join("{:02X}".format(byte) for byte in uid[:4]), "OK" if bcc_ok else "BCC error")
    else:
        print("failed", uid)
```

##### ENV-IV

ENV-IV measures temperature, humidity, and pressure.

- SHT40, address `0x44`: temperature and humidity
- BMP280, address `0x76`: pressure, and also its own temperature

Final temperature and humidity come from SHT40. Pressure comes from BMP280. The two temperature readings may differ by a few tenths of a degree because they come from two chips.

SHT40 has no register address. Write `0xFD` first, wait about `10 ms`, then read 6 bytes. A naked read times out. The 6 bytes are temperature high byte, temperature low byte, temperature CRC, humidity high byte, humidity low byte, and humidity CRC. CRC initial value is `0xFF`, polynomial `0x31`.

BMP280 chip ID register `0xD0` is expected to return `[88]`, that is `0x58`. Read the 12 calibration pairs starting at `0x88`, then write forced measurement `0xF4=0xB6`, wait about `100 ms`, and read the raw temperature and pressure. In this host polling flow, do not use normal mode `0xB7` to wait for the measuring bit to clear.

```python
SHT40_ADDR = 0x44
BMP280_ADDR = 0x76

def sht40_crc(raw_word):
    crc = 0xFF
    for byte in ((raw_word >> 8) & 0xFF, raw_word & 0xFF):
        crc ^= byte
        for _ in range(8):
            if crc & 0x80:
                crc = ((crc << 1) ^ 0x31) & 0xFF
            else:
                crc = (crc << 1) & 0xFF
    return crc

def read_sht40():
    write_ret = mc.set_i2c_data(SHT40_ADDR, 0xFFFF, [0xFD])
    if write_ret != 1:
        print("failed", write_ret)
        return None
    time.sleep(0.01)
    raw = mc.get_i2c_data(SHT40_ADDR, 0xFFFF, 6)
    if not isinstance(raw, list) or len(raw) != 6:
        print("failed", raw)
        return None

    raw_temp = (raw[0] << 8) | raw[1]
    raw_hum = (raw[3] << 8) | raw[4]
    temp_c = -45.0 + 175.0 * raw_temp / 65535.0
    humidity = -6.0 + 125.0 * raw_hum / 65535.0
    if humidity < 0:
        humidity = 0.0
    if humidity > 100:
        humidity = 100.0
    crc_ok = sht40_crc(raw_temp) == raw[2] and sht40_crc(raw_hum) == raw[5]
    if not crc_ok:
        print("failed", "SHT40 CRC error")
        return None
    return temp_c, humidity

def read_bmp280():
    chip_id = mc.get_i2c_data(BMP280_ADDR, 0xD0, 1)
    if not isinstance(chip_id, list) or chip_id != [0x58]:
        print("failed", chip_id)
        return None

    calib = []
    for index in range(12):
        pair = mc.get_i2c_data(BMP280_ADDR, 0x88 + index * 2, 2)
        if not isinstance(pair, list) or len(pair) != 2:
            print("failed", pair)
            return None
        value = pair[0] | (pair[1] << 8)
        if index != 0 and index != 3 and value >= 0x8000:
            value -= 0x10000
        calib.append(value)

    if mc.set_i2c_data(BMP280_ADDR, 0xF5, [0x00]) != 1 or mc.set_i2c_data(BMP280_ADDR, 0xF4, [0xB6]) != 1:
        print("failed", "BMP280 config failed")
        return None
    time.sleep(0.1)

    temp_raw = mc.get_i2c_data(BMP280_ADDR, 0xFA, 3)
    press_raw = mc.get_i2c_data(BMP280_ADDR, 0xF7, 3)
    if not isinstance(temp_raw, list) or len(temp_raw) != 3 or not isinstance(press_raw, list) or len(press_raw) != 3:
        print("failed", temp_raw, press_raw)
        return None

    adc_temp = ((temp_raw[0] << 16) | (temp_raw[1] << 8) | temp_raw[2]) >> 4
    adc_press = ((press_raw[0] << 16) | (press_raw[1] << 8) | press_raw[2]) >> 4
    var1 = ((((adc_temp >> 3) - (calib[0] << 1)) * calib[1]) >> 11)
    var2 = (((((adc_temp >> 4) - calib[0]) * ((adc_temp >> 4) - calib[0])) >> 12) * calib[2]) >> 14
    t_fine = var1 + var2
    temp_c = ((t_fine * 5 + 128) >> 8) / 100.0

    pressure_pa = 0.0
    p1 = t_fine - 128000
    p2 = p1 * p1 * calib[8]
    p2 = p2 + ((p1 * calib[7]) << 17)
    p2 = p2 + (calib[6] << 35)
    p1 = ((p1 * p1 * calib[5]) >> 8) + ((p1 * calib[4]) << 12)
    p1 = (((1 << 47) + p1) * calib[3]) >> 33
    if p1 != 0:
        pressure = 1048576 - adc_press
        pressure = (((pressure << 31) - p2) * 3125) // p1
        pa = (calib[11] * (pressure >> 13) * (pressure >> 13)) >> 25
        pb = (calib[10] * pressure) >> 19
        pressure = ((pressure + pa + pb) >> 8) + (calib[9] << 4)
        pressure_pa = pressure / 256.0
    return temp_c, pressure_pa / 100.0

sht40_result = read_sht40()
bmp280_result = read_bmp280()
if sht40_result is not None and bmp280_result is not None:
    temperature_c, humidity = sht40_result
    _, pressure_hpa = bmp280_result
    print("temperature {:.2f} C".format(temperature_c))
    print("humidity {:.2f} %RH".format(humidity))
    print("pressure {:.2f} hPa".format(pressure_hpa))
else:
    print("failed", "ENV-IV read incomplete")
```

##### 1-to-3 HUB

The HUB is a passive dock that expands the base 4-pin port into 3 ports. It has no chip and no I2C address, so there is no "HUB data" to read. The three ports are wired in parallel. Plugged-in sensors are still accessed at their original addresses.

Verified combination: RFID2 and ENV-IV on the HUB at the same time. RFID2 version `[21]` and ENV-IV temperature, humidity, and pressure can be read together. Modules that share the bus must have different addresses, for example Joystick2 `0x63`, Ultrasonic `0x57`, RFID2 `0x28`, and ENV-IV `0x44` plus `0x76`.

```python
RFID_ADDR = 0x28
SHT40_ADDR = 0x44
BMP280_ADDR = 0x76

rfid_version = mc.get_i2c_data(RFID_ADDR, 0x37, 1)
if not isinstance(rfid_version, list) or rfid_version != [0x15]:
    print("failed", rfid_version)
else:
    print("RFID2", rfid_version)

write_ret = mc.set_i2c_data(SHT40_ADDR, 0xFFFF, [0xFD])
if write_ret != 1:
    print("failed", write_ret)
else:
    time.sleep(0.01)
    sht40_raw = mc.get_i2c_data(SHT40_ADDR, 0xFFFF, 6)
    if isinstance(sht40_raw, list) and len(sht40_raw) == 6:
        print("SHT40", sht40_raw)
    else:
        print("failed", sht40_raw)

bmp_id = mc.get_i2c_data(BMP280_ADDR, 0xD0, 1)
if isinstance(bmp_id, list) and bmp_id == [0x58]:
    print("BMP280", bmp_id)
else:
    print("failed", bmp_id)
```

Full temperature, humidity, and pressure conversion still follows the ENV-IV example above. The HUB only puts multiple ports on the same bus.

##### Failures to distinguish during testing

| Symptom | Meaning |
|---|---|
| Read returns `1` / `2` / `3` / `-1` | No slave, timeout, invalid parameter, or no reply |
| Ultrasonic read fails immediately after start | Did not wait `100~120 ms` |
| ToF `status != 11`, distance `8190` / `8191` | This ranging is invalid; the module is still online |
| RFID version can be read, polling fails | Module is online; no card, or the card is too far |
| Naked SHT40 read times out | Measurement command `0xFD` has not been written |
| Write returns `[0, 1]` | The device did not acknowledge the write. Check its address, power supply and wiring. |

### 13. WLAN Setting

**UNO R4 WiFi** configuration is best done over USB. The SSID and password are limited to 32 and 64 UTF-8 bytes respectively. The R4 reconnects after `set_ssid_pwd()`. The result of `get_ssid_pwd()` is `(account, password)`. Keep it out of logs. `set_server_port()` accepts 1–32767 and restarts the TCP service. Reconnect using the new port. Network settings and the port persist across power cycles. Setters return `1` on acknowledgement. Missing or invalid replies return `-1`. Out-of-range arguments raise `MyCobot280DataException`.

#### `set_ssid_pwd(account, password)`

- **function:** Change connected wifi. (M5 and UNO R4 WiFi)
- **Parameters:**
  - `account` (`str`) new wifi account
  - `password` (`str`) new wifi password
- **Return value:**
   - `1`: complete

#### `get_ssid_pwd()`

- **function:** Get connected wifi account and password. (M5 and UNO R4 WiFi)
- **Return value:** (account, password)

#### `get_wifi_ip_port()`

- **Function:** Read the current WiFi IPv4 address and saved TCP port (command `0xB3`). Requires UNO R4 WiFi firmware V1.0.1 or later. Use USB serial to find the address before connecting. An existing Socket client can also query it.
- **Return value:**
  - `(ip, port)` with a string IP address and an integer port, for example `('192.168.1.23', 9000)`.
  - If WiFi is disconnected or no IP address has been assigned, the result is `('0.0.0.0', port)` with the saved port. Wait for an address before connecting.
  - `-1` if the reply is missing or invalid.

#### `set_server_port(port)`

- **function:** Change the connection port of the server
- **Parameters:**
  - `port` (`int`) The new connection port of the server.
- **Return value:**
   - `1`: complete

### 14. TOF

#### `get_tof_distance()`

- **function:** Get the detected distance (Requires external distance detector)
- **Return value:** (int) The unit is mm.

### 15. Communication mode

#### `set_transponder_mode(mode)`

- **function:** Set basic communication mode
- **Parameters:**
  - `mode` : 0 - Turn off transparent transmission，1 - Open transparent transmission
- **Return value:**
   - `1`: complete

#### `get_transponder_mode()`

- **function:** Get basic communication mode
- **Parameters:**
- **Return value:**
   - `1`: Open transparent 
   - `0`: Turn off transparent transmission

### 16. Cartesian space coordinate parameter setting

#### `set_tool_reference(coords)`

- **function:** Set tool coordinate system.
  - **Parameters**：
    - `coords`: (`list`) [x, y, z, rx, ry, rz].

    | Coord Id | range      |
    | ---- |------------|
    | x | -280 ~ 280 |
    | y | -280 ~ 280 |
    | z | -280 ~ 280 |
    | rx | -180 ~ 180 |
    | ry | -180 ~ 180 |
    | rz | -180 ~ 180 |

- **Return value:** 
  - `1`: complete

#### `get_tool_reference(coords)`

- **function:** Get tool coordinate system.
- **Return value:** (`list`) [x, y, z, rx, ry, rz]

#### `set_world_reference(coords)`

- **function:** Set world coordinate system.
- **Parameters**：
  - `coords`: (`list`) [x, y, z, rx, ry, rz].

    | Coord Id | range        |
    | ---- |--------------|
    | x | -280 ~ 280   |
    | y | -280 ~ 280   |
    | z | -280 ~ 280   |
    | rx | -3.14 ~ 3.14 |
    | ry | -3.14 ~ 3.14 |
    | rz | -3.14 ~ 3.14 |

- **Return value:** 
  - `1`: complete

#### `get_world_reference()`

- **function:** Get world coordinate system.
- **Return value:** `list` [x, y, z, rx, ry, rz].

#### `set_reference_frame(rftype)`

- **function:** Set base coordinate system.
- **Parameters：**`rftype`: 0 - base 1 - tool.
- **Return value:**
   - `1`: complete

#### `get_reference_frame()`

- **function:** Get base coordinate system.
- **Return value:** (`list`) [x, y, z, rx, ry, rz].

#### `set_movement_type(move_type)`

- **function:** Set movement type.
- **Parameters**：
  - `move_type`: 1 - movel, 0 - moveJ.
- **Return value:**
   - `1`: complete

#### `get_movement_type()`

- **function:** Get movement type.
- **Return value:**
  - `1` - movel
  - `0` - moveJ

#### `set_end_type(end)`

- **function:** Set end coordinate system
- **Parameters:**
  - `end (int)`: `0` - flange, `1` - tool
- **Return value:**
   - `1`: complete

#### `get_end_type()`

- **function:** Obtain the end coordinate system
- **Return value:**
  - `0` - flange
  - `1` - tool


### 17. Raspberry pi -- GPIO

#### `gpio_init()`

- **function**: Init GPIO module, and set BCM mode.
- **Return value:**
   - `1`: complete

#### `gpio_output(pin, v)`

- **function**: Set GPIO port output value.

- **Parameters**

  - `pin` (`int`) Pin number.
  - `v` (`int`): 0 / 1
- **Return value:**
   - `1`: complete

### 18. utils (module)

This module supports some helper methods. Use the code entered at the beginning of the file to import the module:

```python
from pymycobot import utils
```

#### `utils.get_port_list()`

- **Function**: Get a list of all current serial port numbers

- **Return value:** Serial port list (`list`)

#### `utils.detect_port_of_basic()`

- **Function**: Return the first detected serial port number of M5 Basic. (Only one serial port number will be returned)

- **Return value:** Return the detected port number. If no serial port number is detected, it will return: None

## MyCobot 280 Socket

> Note:
> raspberryPi version Only supports python3
> The robotic arm that uses this class of premise has a server and has been turned on.

Use TCP/IP to control the robotic arm

### Client

```python
# demo
from pymycobot import MyCobot280Socket
# Port 9000 is used by default
mc = MyCobot280Socket("192.168.10.10", 9000, timeout=1.0)

res = mc.get_angles()
print(res)

mc.send_angles([0,0,0,0,0,0],20)
...
```

### Server

Server file is in the `demo folder`,For details, please check the [Server_280.py](../demo/Server_280.py) file in the demo folder

For Arduino UNO Q with the Bridge RPC socket server, use [Server_280_UNOQ.py](../demo/Server_280_UNOQ.py). This server calls `XferBridgeMsg` internally and does not depend on the `/dev/mycobot` serial device. The client still uses `MyCobot280Socket(ip, 9000)`, and the socket read timeout can be configured with the `timeout` parameter when needed.

### socket control

> Note:
> Most of the methods are the same as the class MyCobot280, only the new methods are listed here.


#### `set_gpio_mode(mode)`

- **function**: Set pin coding method.

- **Parameters**

  - `mode` (`str`) "BCM" or "BOARD".

#### `set_gpio_out(pin_no, mode)`

- **function**: Set the pin as input or output.

- **Parameters**

  - `pin_no` (`int`) pin id.
  - `mode` (`str`) "in" or "out"

#### `set_gpio_output(pin_no, state)`

- **function**: Set the pin to high or low level.

- **Parameters**

  - `pin_no` (`int`) pin id.
  - `state` (`int`) 0 or 1

#### `get_gpio_in(pin_no)`

- **function**: Get pin level status.

- **Parameters**

  - `pin_no` (`int`) pin id.
- **Return value:** `0` is low level `1` is high level
