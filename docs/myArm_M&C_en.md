# MyArm

[toc]
## API usage instructions

> API (Application Programming Interface), also known as Application Programming Interface functions, are predefined functions. When using the following Description interfaces, please import our API library at the beginning by entering the following code, otherwise it will not run successfully:

```python
# Example
from pymycobot import MyArmM

mam = MyArmM('/dev/ttyAMA1')

# Gets the current angle of all joints
angles = mam.get_joints_angle()
print(angles)

# Set 1 joint to move to 40 and speed to 20
mam.set_joint_angle(1, 40, 20)
```

## MyArmAPI(M&C)

> This interface is shared by `MyArmM` and `MyArmC`
 
### 1. Robot status


#### `get_robot_modified_version()`

- **Description:** Get the bot correction version number

- **Returns:** Main controller firmware revision (`int`). Returns `None` if no valid data is received.

#### `get_robot_firmware_version()`

- **Description:** Obtaining the Robot Firmware Version (Major and Minor Versions)

- **Returns:** Main controller firmware version (`float`), calculated by dividing the raw value by 10. Returns `None` if no valid data is received.

#### `get_robot_tool_modified_version()`

- **Description:** Get the remediation version of the bot tool

- **Returns:** Atom firmware revision (`int`). Returns `None` if no valid data is received.

#### `get_robot_tool_firmware_version()`

- **Description:** Get the Robot Tool Firmware Version (End Atom)

- **Returns:** Atom firmware version (`float`), calculated by dividing the raw value by 10. Returns `None` if no valid data is received.

#### `set_robot_err_check_state(status)`

- **Description:** Set Error Detection Status You can turn off error detection, but do not turn it off unless necessary

- **Parameters:**

  - **status (int): 1 open; o close**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_robot_err_check_state()`

- **Description:** Read error detection status

- **Returns:** `1` if error detection is enabled, `0` if disabled. Returns `None` if no valid data is received.

#### `get_robot_error_status()`

- **Description:** Get the bot error status

- **Returns:** A list of error states in joint order. Each entry is `0` for no error or a list of zero-based error bit indices. For example, `[[1, 3], 0, 0, 0, 0, 0, 0, 0]` means bits 1 and 3 are set for the first joint. The read timeout is 90 seconds. Returns `None` if no valid data is received.

#### `get_robot_power_status()`

- **Description:** Get the robot power status

- **Returns:** `1` if powered on, `0` if powered off. Returns `None` if no valid data is received.

#### `set_robot_power_on()`

- **Description:** Set the robot to power on

- **Returns:** The acknowledgement value from the device (`int`). Returns `None` if no valid data is received.

#### `set_robot_power_off()`

- **Description:** Set the robot to power off

- **Returns:** The acknowledgement value from the device (`int`). Returns `None` if no valid data is received.

#### `clear_robot_err()`

- **Description:** Clear the robot abnormality Ignore the error joint and continue to move

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `set_recv_queue_max_len(max_len)`

- **Description:** Set the total length of the receiving command queue

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_recv_queue_max_len()`

- **Description:** The total length of the read command queue, the default length is 100

- **Returns:** Maximum number of commands the receive queue can hold (`int`). Returns `None` if no valid data is received.

#### `clear_recv_queue()`

- **Description:** Clear the queue for receiving commands

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_recv_queue_len()`

- **Description:** The current length of the read receive queue

- **Returns:** Current number of commands in the receive queue (`int`). Returns `None` if no valid data is received.

### 2. Joint servo control

#### `get_joint_angle(joint_id)`

- **Description:** Gets the current angle of the specified joint

- **Parameters:**

  - **joint_id (int): 0 - 254**

- **Returns:** Current angle of the specified joint in degrees (`float`). Returns `None` if no valid data is received.

#### `get_joints_angle()`

- **Description:** Gets the current angle of all joints

- **Returns:** Current joint angles in degrees, in joint order (`list[float]`). Returns `None` if no valid data is received.

#### `get_joints_max()`

- **Description:** Read the maximum angle of all joints

- **Returns:** Upper angle limits in degrees, in joint order (`list[float]`). Returns `None` if no valid data is received.

#### `get_joints_min()`

- **Description:** Read the minimum angle of all joints

- **Returns:** Lower angle limits in degrees, in joint order (`list[float]`). Returns `None` if no valid data is received.

#### `get_joints_coord()`

- **Description:** Read the current position and orientation of the end effector.
- **Returns:** A list `[x, y, z, rx, ry, rz]` containing three position coordinates in millimeters followed by three orientation angles in degrees. Returns `None` if no valid data is received.

### 3. Servo motor control

#### `set_servo_calibrate(servo_id)`

- **Description:** Sets the zero position of the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_servo_encoder(servo_id)`

- **Description:** Gets the current encoder potential value for the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

- **Returns:** Encoder value of the specified servo (`int`), from 0 to 4095. Returns `None` if no valid data is received.

#### `get_servos_encoder()`

- **Description:** Obtain the current encoder potential values for multiple servo motors

- **Returns:** Encoder values in servo order (`list[int]`). Returns `None` if no valid data is received.

#### `get_servos_speed()`

- **Description:** Gets the current movement speed of multiple servo motors

- **Returns:** Current speeds in servo order (`list[int]`). Returns `None` if no valid data is received.

#### `is_all_servos_enabled()`

- **Description:** Get the connection status of multiple servo motors

- **Returns:** Connection status for each of the eight servos (`list[int]`). Each entry is `1` for a successful connection or `0` for a failed connection. Returns `None` if no valid data is received.

#### `get_servos_temp()`

- **Description:** Obtain the temperature of multiple servo motors

- **Returns:** Temperatures in servo order (`list[int]`). Returns `None` if no valid data is received.

#### `get_servos_voltage()`

- **Description:** Get the voltage of multiple servo motors

- **Returns:** Voltages in servo order (`list[float]`). Each raw value is divided by 10. Returns `None` if no valid data is received.

#### `get_servos_current()`

- **Description:** Obtain the current of multiple servo motors

- **Returns:** Current readings in servo order (`list[int]`). Returns `None` if no valid data is received.

#### `get_servos_status()`

- **Description:** Get all the statuses of multiple servo motors

- **Returns:** A list of servo states in servo order. Each entry is `0` for no error or a list of zero-based error bit indices such as `[1, 3]`. Returns `None` if no valid data is received.

#### `get_servos_protect_current()`

- **Description:** Obtain multiple servo motor protection currents

- **Returns:** Protection current values in servo order (`list[int]`). Returns `None` if no valid data is received.

#### `set_servo_enabled(joint_id, state)`

- **Description:** Set the servo motor torque switch

- **Parameters:**

  - **joint_id (int): 0-254 254-all**

  - **state: 0/1**
    - **1: focus**
    - **0: release**

- **Returns:** `None`. The method sends the command without waiting for a reply.

### 4. Servo motor system parameter modification

#### `set_servo_p(servo_id, data)`

- **Description:** Sets the proportionality factor of the position loop P of the specified servo motor

- **Parameters:**

  - **servo_id (int): 0-254**

  - **data (int): 0-254**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_servo_p(servo_id)`

- **Description:** Reads the position loop P scale factor of the specified servo motor

- **Parameters:**

  - **servo_id (int): 0-254**

- **Returns:** Position loop P gain of the specified servo (`int`). Returns `None` if no valid data is received.

#### `set_servo_i(servo_id, data)`

- **Description:** Set the proportional factor of the position ring I of the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

  - **data (int): 0 - 254**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_servo_i(servo_id)`

- **Description:** Reads the position loop I scale factor of the specified servo motor

- **Returns:** Position loop I gain of the specified servo (`int`). Returns `None` if no valid data is received.

#### `set_servo_d(servo_id, data)`

- **Description:** Sets the proportional factor for the position ring D of the specified servo motor

- **Parameters:**

  - **servo_id (int): 0-254**

  - **data (int): 0-254**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_servo_d(servo_id)`

- **Description:** Reads the position ring D scale factor for the specified servo motor

- **Parameters:**

  - **servo_id (int): 0-254**

- **Returns:** Position loop D gain of the specified servo (`int`). Returns `None` if no valid data is received.

#### `set_servo_cw(servo_id, data)`

- **Description:** Sets the clockwise insensitivity zone of the encoder for the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

  - **data (int): 0 - 32**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_servo_cw(servo_id)`

- **Description:** Reads the clockwise insensitive area of the encoder for the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

- **Returns:** Clockwise deadband setting of the specified servo (`int`). Returns `None` if no valid data is received.

#### `set_servo_cww(servo_id, data)`

- **Description:** Sets the counterclockwise insensitive zone of the encoder for the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

  - **data (int): 0 - 32**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_servo_cww(servo_id)`

- **Description:** Reads the counterclockwise insensitive area of the encoder of the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

- **Returns:** Counterclockwise deadband setting of the specified servo (`int`). Returns `None` if no valid data is received.

#### `set_servo_system_data(servo_id, addr, data, mode)`

- **Description:** Set the system parameters for the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254:**

  - **addr (int):**

  - **data (int): 0 - 4096**

  - **mode (int): 1 - data 1byte. 2 - data 2byte**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_servo_system_data(servo_id, addr, mode)`

- **Description:** Read the system parameters of the specified servo motor

- **Parameters:**

  - **servo_id (int): 0 - 254**

  - **addr (int):**

  - **mode (int): 1 - data 1byte. 2 - data 2byte**

- **Returns:** Parameter value read from the specified servo address (`int`). Returns `None` if no valid data is received.

#### `restore_servo_system_param(servo_id)`

- **Description:** Restore the system parameters of the specified servo.
- **Parameters:** `servo_id` (`int`) is the servo ID, from 1 to 8.
- **Returns:** `None`. The method sends the command without waiting for a reply.

### 5. IO control

#### `set_master_out_io_state(io_number, status)`

- **Description:** Set the host I/O pin status

- **Parameters:**

  - **io_number: 1 - 2**

  - **status: 0/1; 0: low; 1: high. default: 1**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_master_in_io_state(io_number)`

- **Description:** get the host I/O pin status

- **Parameters:**

  - **io_number (int): 1 - 2**

- **Returns:** `1` for a high input level, `0` for a low input level. Returns `None` if no valid data is received.

#### `set_tool_out_io_state(io_number, status)`

- **Description:** Set the Atom pin status

- **Parameters:**

  - **io_number (int): 1 - 2**

  - **status: 0 or 1; 0: low; 1: high. default: 1**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `get_tool_in_io_state(io_number)`

- **Description:** Get the Atom pin status

- **Parameters:**

  - **io_number (int): pin number**

- **Returns:** `1` for a high input level, `0` for a low input level. Returns `None` if no valid data is received.

### 6. Atom control

#### `set_tool_led_color(r, g, b)`

- **Description:** Set the Atom LED color

- **Parameters:**

  - **r: 0-255**

  - **g: 0-255**

  - **b: 0-255**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `is_tool_btn_clicked()`

- **Description:** read the atom press status

- **Returns:** `MyArmM` returns one button state (`int`). `MyArmC` returns a list of states for the selected buttons (`list[int]`). `1` means pressed and `0` means released. Returns `None` if no valid data is received.

# MyArmM

> Only `MyArmM` interfaces are available

### 1. Joint servo control

#### `set_joint_angle(joint_id, angle, speed)`

- **Description:** Sets the individual joints to move to the target angle

- **Parameters:**

  - **joint_id (int) : 0 - 254**

  - **angle (int) : 0 - 254**

  - **speed (int) : 1 - 100**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `set_joints_angle(angles, speed)`

- **Description:** Sets all joints to move to the target angle

- **Parameters:**

  - **angles (list[int]):  0 - 254**

  - **speed (int): 0 - 100**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `is_robot_moving()`

- **Description:** See if the robot is moving

- **Returns:** `1` if moving, `0` if stationary. Returns `None` if no valid data is received.

#### `stop_robot()`

- **Description:** The robot stops moving

- **Returns:** `None`. The method sends the command without waiting for a reply.

### 2. Servo motor control

#### `set_servo_encoder(servo_id, encoder, speed)`

- **Description:** Sets the individual motor motion to the target encoder potential value

- **Parameters:**

  - **servo_id: (int) 0 - 254**

  - **encoder: (int) 0 - 4095**

  - **speed: (int) 1 - 100**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `set_servos_encoder(positions, speed)`

- **Description:** Set the encoder potential value for multiple motors moving to the target

- **Parameters:**

  - **positions (list[int * 8]): 0 - 4095:**

  - **speed (int): 1 - 100:**

- **Returns:** `None`. The method sends the command without waiting for a reply.

#### `set_servos_encoder_drag(encoders, speeds)`

- **Description:** Set multiple servo motors with a specified speed to the target encoder potential value

- **Returns:** `None`. The method sends the command without waiting for a reply.

### 3. IO control
#### `get_assist_in_io_state(io_number)`

- **Description:** Get the auxiliary pin status

- **Parameters:**

  - **io_number (int): 1 - 6**

- **Returns:** A list containing the auxiliary input level (`list[int]`), such as `[1]` for high or `[0]` for low. Returns `None` if no valid data is received.

#### `set_assist_out_io_state(io_number, status)`

- **Description:** Set the auxiliary pin status

- **Parameters:**

  - **io_number: 1 - 6**

  - **status: 0/1; 0: low; 1: high. default: 1**

- **Returns:** `None`. The method sends the command without waiting for a reply.

### 4. SD card detection

#### `is_sd_insert()`

- **Description:** Check whether an SD card is inserted.
- **Returns:**
  - `1` if a card is inserted.
  - `0` if no card is inserted.
  - `None` if no valid data is received.
