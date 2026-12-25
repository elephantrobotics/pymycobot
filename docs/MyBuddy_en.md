# myBuddy 280

These methods apply to the serial class `MyBuddy` and the network class `MyBuddySocket`. Section 8 is specific to Socket connections and section 9 to the serial class.

```python
from pymycobot import MyBuddy

mb = MyBuddy("/dev/ttyACM0", 115200)
print(mb.get_angles(1))
```

- Valid `id` and `ids` values are listed per method. 0 selects all parts, 1 the left arm, 2 the right arm and 3 the waist. Coordinate conversions use a separate `arm` selector.
- Joint and servo numbers normally range from 1 to 6 per arm. Angles are in degrees unless specified in radians. A pose is `[x, y, z, rx, ry, rz]` in axis order 1–6, with positions in millimeters and rotations in degrees.
- Unless noted, a query returns `None` if no matching reply arrives. A single-value query may return `-1` for an empty decoded list. A write that does not wait for a reply returns `None`, which does not confirm motion completion.

### 1. Power, status and errors

**1.1** `power_on(id=0)`

- **Function:** Power on the selected parts. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**1.2** `power_off(id=0)`

- **Function:** Power off the selected parts. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**1.3** `is_power_on(id=0)`

- **Function:** Check power status. `id` accepts 0/1/2/3.
- **Returns:** `1` powered on, `0` powered off.

**1.4** `is_controller_connected(id=0)`

- **Function:** Check the controller connection. `id` accepts 0/1/2/3.
- **Returns:** `1` connected, `0` disconnected.

**1.5** `get_system_version()`

- **Function:** Read the system version.
- **Returns:** Device version value (`int`).

**1.6** `read_next_error(id=0)`

- **Function:** Read the next error record. `id` accepts 0/1/2/3.
- **Returns:** Decoded list. For bit fields, `0` means no error and each nonzero entry becomes a list of error bit indices.

**1.7** `get_error_information(ids=0)`

- **Function:** Read motion errors. Use `ids=0` for all parts. `ids` accepts 0/1/2/3.
- **Returns:** List of codes. `0` no error, `1–6` joint limit, `16–19` collision protection, `32` no inverse solution, `33–34` no adjacent solution for linear motion.

**1.8** `clear_error_information(ids=0)`

- **Function:** Clear motion error records. Use `ids=0` for all parts. `ids` accepts 0/1/2/3.
- **Returns:** List of acknowledgement values from the device.

**1.9** `release_all_servos(id=0)`

- **Function:** Release all servos on the selected parts. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**1.10** `release_servo(id, servo_id)`

- **Function:** Release the specified servo. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**1.11** `set_free_mode(id, value)`

- **Function:** Set `value` to `1` to enable free movement or `0` to disable it. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**1.12** `is_free_mode(id)`

- **Function:** Check free movement mode. `id` accepts 0/1/2/3.
- **Returns:** `1` enabled, `0` disabled, `-1` if no data is available.

**1.13** `set_fresh_mode(id, mode)`

- **Function:** Set `mode` to `0` for queued execution or `1` to prioritize the latest command. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**1.14** `get_fresh_mode(id)`

- **Function:** Read the command refresh mode. `id` accepts 1/2.
- **Returns:** `0` queued, `1` latest command first.

### 2. Motion status and joint limits

**2.1** `pause(id)`

- **Function:** Pause motion. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**2.2** `resume(id)`

- **Function:** Resume paused motion. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**2.3** `stop(id)`

- **Function:** Stop motion. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**2.4** `is_paused(id)`

- **Function:** Check whether motion is paused. `id` accepts 0/1/2/3.
- **Returns:** `1` paused, `0` not paused.

**2.5** `is_moving(id)`

- **Function:** Check motion status. `id` accepts 0/1/2/3.
- **Returns:** `1` moving, `0` stationary.

**2.6** `get_speed(id)`

- **Function:** Read the speed setting. `id` accepts 1/2/3.
- **Returns:** Speed setting (`int`).

**2.7** `set_speed(id, speed)`

- **Function:** Set `speed` from 0 to 100. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**2.8** `get_joint_min_angle(id, joint_id)`

- **Function:** Read the lower joint limit. `id` accepts 1/2/3.
- **Returns:** Lower limit in degrees (`float`).

**2.9** `get_joint_max_angle(id, joint_id)`

- **Function:** Read the upper joint limit. `id` accepts 1/2/3.
- **Returns:** Upper limit in degrees (`float`).

**2.10** `set_joint_min(id, joint_id, angle)`

- **Function:** Set the lower joint limit, `angle` in degrees (0–180). `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**2.11** `set_joint_max(id, joint_id, angle)`

- **Function:** Set the upper joint limit, `angle` in degrees (0–180). `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**2.12** `joint_brake(id, joint_id)`

- **Function:** Brake the specified joint. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

### 3. Joint and Cartesian motion

**3.1** `get_angle(id, joint_id)`

- **Function:** Read one joint angle. `joint_id=7` selects the gripper. `id` accepts 0/1/2/3.
- **Returns:** Angle in degrees (`float`).

**3.2** `get_angles(id)`

- **Function:** Read all joint angles of one arm. `id` accepts 1/2.
- **Returns:** Joint angles in degrees (`list[float]`).

**3.3** `send_angle(id, joint, angle, speed)`

- **Function:** Move `joint` (1–6) to `angle` in degrees at `speed` 1–100. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**3.4** `send_angles(id, degrees, speed)`

- **Function:** Move one arm to the six angles in `degrees` at `speed` 1–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**3.5** `send_angles_auto(id, degrees, _time)`

- **Function:** Send six joint angles with a timing parameter. Set `_time` from 1 to 100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**3.6** `get_radians(id)`

- **Function:** Read joint angles of one arm in radians. `id` accepts 1/2.
- **Returns:** Angles in radians (`list[float]`), rounded to three decimal places.

**3.7** `send_radians(id, radians, speed)`

- **Function:** Send six angles in radians at `speed` 0–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**3.8** `get_coord(id, joint_id)`

- **Function:** Read the coordinate component selected by `joint_id`. `id` accepts 0/1/2/3.
- **Returns:** Position or orientation component (`float`). The waist returns an angle.

**3.9** `get_coords(id)`

- **Function:** Read the end pose of one arm. `id` accepts 1/2.
- **Returns:** Six-element pose list.

**3.10** `send_coord(id, coord, data, speed)`

- **Function:** Set axis `coord` (1–6) to `data` at `speed` 0–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**3.11** `send_coords(id, coords, speed, mode)`

- **Function:** Send a target pose at `speed` 0–100. Use `mode` `0` for joint, `1` for linear or `2` for circular motion. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**3.12** `is_in_position(id, data, mode)`

- **Function:** Check a target in joint (`mode=0`) or Cartesian (`mode=1`) space. Supply six values for one arm, a one-element list for the waist or `[left, right, [waist]]` for all parts. `id` accepts 0/1/2/3.
- **Returns:** `1` reached, `0` not reached, `-1` error.

**3.13** `sync_send_angles(id, degrees, speed, timeout=15)`

- **Function:** Send six target angles at speed 0–100 and poll for arrival. `timeout` is in seconds. `id` accepts 1/2.
- **Returns:** `self` on arrival or timeout. Use `is_in_position(id, degrees, 0)` to verify arrival.

**3.14** `sync_send_coords(id, coords, speed, mode=0, timeout=15)`

- **Function:** Send a target pose and poll for arrival. Speed and mode follow `send_coords()`. `timeout` is in seconds. `id` accepts 1/2.
- **Returns:** `self` on arrival or timeout. Use `is_in_position(id, coords, 1)` to verify arrival.

**3.15** `wait(t)`

- **Function:** Sleep for `t` seconds (nonnegative) in the calling Python thread. Robot motion continues.
- **Returns:** The current instance (`self`) for method chaining.

### 4. Jog control

**4.1** `jog_absolute(id, joint_id, angle, speed)`

- **Function:** Jog to the target angle at `speed` 0–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**4.2** `jog_angle(id, joint_id, direction, speed)`

- **Function:** Jog one joint continuously. `direction` is `0` to decrease or `1` to increase. Speed is 0–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**4.3** `jog_coord(id, coord_id, direction, speed)`

- **Function:** Jog axis `coord_id` (1–6). `direction` is `0` for negative or `1` for positive. Speed is 0–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**4.4** `jog_inc_coord(axis, increment, speed)`

- **Function:** Step both arms together on `axis` 1–6 by `increment` in mm or degrees at `speed` 1–100.
- **Returns:** `None`. Does not wait for a reply.

**4.5** `jog_increment(id, joint_id, increment, speed)`

- **Function:** Step one joint by `increment` at `speed` 1–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**4.6** `jog_stop(id)`

- **Function:** Stop jogging the selected arm. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

### 5. Servos and encoders

**5.1** `focus_servo(id, servo_id)`

- **Function:** Power on the selected servo. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**5.2** `is_servo_enable(id, servo_id)`

- **Function:** Check one servo. `id` accepts 1/2/3.
- **Returns:** `1` enabled, `0` disabled.

**5.3** `is_all_servo_enable(id)`

- **Function:** Check whether all selected servos are enabled. `id` accepts 1/2/3.
- **Returns:** `1` all enabled, `0` otherwise.

**5.4** `set_servo_calibration(id, servo_no)`

- **Function:** Calibrate the current position of the selected servo as zero. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**5.5** `get_servo_data(id, servo_no, data_id)`

- **Function:** Read register `data_id` on the selected servo. `id` accepts 1/2/3.
- **Returns:** Register value (`int`), interpreted according to the address.

**5.6** `set_servo_data(id, servo_no, data_id, value)`

- **Function:** Write `value` to register `data_id`. Check the register range and write permissions first. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**5.7** `get_servo_speeds(id)`

- **Function:** Read the joint speeds of one arm. `id` accepts 1/2.
- **Returns:** List of speeds in steps per second.

**5.8** `get_servo_status(id)`

- **Function:** Read servo status. `id` accepts 1/2/3.
- **Returns:** List of states. `0` means normal. An error entry lists zero-based bit indices, e.g. `[1, 3]`.

**5.9** `get_servo_temps(id)`

- **Function:** Read servo temperatures. `id` accepts 1/2/3.
- **Returns:** List of temperatures in °C.

**5.10** `get_servo_voltages(id)`

- **Function:** Read servo voltages. `id` accepts 1/2/3.
- **Returns:** Voltages in volts (`list[float]`), each raw value divided by 10.

**5.11** `get_encoder(id, joint_id)`

- **Function:** Read one joint encoder. `id` accepts 1/2/3.
- **Returns:** Encoder value (`int`).

**5.12** `get_encoders(id)`

- **Function:** Read encoder data. `id` accepts 0/1/2.
- **Returns:** List of encoder readings for one arm. The combined report (`id=0`) also includes speeds.

**5.13** `set_encoder(id, joint_id, encoder, speed)`

- **Function:** Move one joint to target encoder value `encoder` at the specified speed. `id` accepts 1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**5.14** `set_encoders(id, encoders, speed)`

- **Function:** For one arm, pass six encoder targets and a speed. For `id=0`, supply both `encoders` and `speed` in this order: seven left, seven right, one waist. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**5.15** `set_encoders_drag(id, encoders, speeds)`

- **Function:** Send six encoder targets and matching speeds for one arm. Obtain speeds with `get_servo_speeds(id)`. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

### 6. Atom tool IO

**6.1** `set_tool_pin_mode(id, pin_no, pin_mode)`

- **Function:** Configure tool pin `pin_no` (1–5). Use `pin_mode` `0` for input or `1` for output. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**6.2** `set_tool_digital_output(id, pin_no, pin_signal)`

- **Function:** Set tool pin 1–5 to low (`pin_signal=0`) or high (`1`). `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**6.3** `get_tool_digital_input(id, pin_no)`

- **Function:** Read tool pin 1–5. `id` accepts 1/2.
- **Returns:** `0` low, `1` high.

**6.4** `set_tool_pwm_output(id, channel, frequency, pin_val)`

- **Function:** Set `channel` 1–5. Use `frequency` `0` for 1 MHz or `1` for 10 MHz. `pin_val` is the duty cycle (0–100%). `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**6.5** `set_tool_color(id, r=0, g=0, b=0)`

- **Function:** Set the tool LED color. Each of `r`, `g` and `b` is an integer from 0 to 255. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

### 7. Gripper

**7.1** `get_gripper_value(id)`

- **Function:** Read the gripper opening. `id` accepts 1/2.
- **Returns:** Gripper opening value (`int`).

**7.2** `is_gripper_moving(id)`

- **Function:** Check gripper motion. `id` accepts 1/2.
- **Returns:** `1` moving, `0` stationary.

**7.3** `set_gripper_state(id, flag, sp)`

- **Function:** Open (`flag=0`) or close (`1`) the gripper at speed `sp` (1–100). `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**7.4** `set_gripper_value(id, value, speed)`

- **Function:** Set opening `value` and `speed`, both from 0 to 100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**7.5** `set_gripper_calibration(id)`

- **Function:** Calibrate the current gripper position as zero (encoder value 2048). `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

### 8. Socket connection and remote GPIO

```python
from pymycobot import MyBuddySocket

mst = MyBuddySocket("192.168.0.1", 9000)
mst.connect("/dev/ttyACM0", "115200")
print(mst.get_angles(1))
```

**8.1** `connect(serialport='/dev/ttyAMA0', baudrate='1000000', timeout='0.1')`

- **Function:** Send the serial port, baud rate and timeout in seconds to the server as strings.
- **Returns:** `None`. Does not wait for a reply.

**8.2** `set_gpio_mode(mode)`

- **Function:** Set the remote numbering scheme to `"BCM"` or `"BOARD"`.
- **Returns:** `None`. Does not wait for a reply.

**8.3** `set_gpio_out(pin_no, mode)`

- **Function:** Set the remote pin direction to `"in"` or `"out"`.
- **Returns:** `None`. Does not wait for a reply.

**8.4** `set_gpio_output(pin_no, state)`

- **Function:** Set the remote pin level using `state` `0` or `1`.
- **Returns:** `None`. Does not wait for a reply.

**8.5** `get_gpio_in(pin_no)`

- **Function:** Read the remote pin level.
- **Returns:** `0` low, `1` high.

### 9. Local Raspberry Pi GPIO and I²C

Local GPIO requires `RPi.GPIO`. Call `set_gpio_init_mode(0)` for BCM mode, then `set_gpio_setup()` to set the direction. Pass base IO numbers 1–16 as `pin_no`. The library converts them automatically.

**9.1** `set_gpio_init_mode(mode=1)`

- **Function:** Initialize `RPi.GPIO`. Use `mode=0` for BCM numbering or `mode=1` for physical BOARD numbering (default).
- **Returns:** `None`.

**9.2** `base_io_to_gpio(pin)`

- **Function:** Convert a base IO number (1–16) or `SCL0`, `SDA0`, `SCL1`, `SDA1`.
- **Returns:** Pin number for the active scheme. Before initialization, uses BCM. Invalid pins return `None`.

**9.3** `set_gpio_setup(pin_no, mode)`

- **Function:** Configure the base pin as input (`mode=0`) or output (`1`).
- **Returns:** `None`.

**9.4** `set_gpio_output(pin_no, v)`

- **Function:** Set the base output low (`v=0`) or high (`1`).
- **Returns:** `None`.

**9.5** `get_gpio_input(pin_no)`

- **Function:** Read the base input pin.
- **Returns:** `0` low, `1` high.

**9.6** `set_gpio_pwm_start(pin_no, freq=0.5, dc=0.5)`

- **Function:** Start PWM on a configured output. `freq` is the frequency in Hz and `dc` the duty cycle (0–100%).
- **Returns:** `None`.

**9.7** `set_gpio_pwm_change_dc(dc)`

- **Function:** Change the active PWM duty cycle (0–100%).
- **Returns:** `None`.

**9.8** `set_gpio_pwm_change_freq(freq)`

- **Function:** Change the active PWM frequency in Hz.
- **Returns:** `None`.

**9.9** `set_gpio_pwm_stop()`

- **Function:** Stop the active PWM signal.
- **Returns:** `None`.

**9.10** `set_gpio_clearup(pin_no=None)`

- **Function:** Release one base pin. Omit `pin_no` to clean up all GPIO channels used by this program.
- **Returns:** `None`. An invalid pin raises `ValueError`.

**9.11** `set_iic_init(IIC_NO)`

- **Function:** Use `smbus2` to open I²C bus `IIC_NO` (0 or 1).
- **Returns:** An `SMBus` instance.

### 10. Coordinate transforms

**10.1** `set_tool_reference(id, coords)`

- **Function:** Set the tool reference pose. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**10.2** `get_tool_reference(id)`

- **Function:** Read the tool reference pose. `id` accepts 0/1/2.
- **Returns:** A pose list, or two nested pose lists for a dual-arm reply.

**10.3** `set_world_reference(id, coords)`

- **Function:** Set the world reference pose. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**10.4** `get_world_reference(id)`

- **Function:** Read the world reference pose. `id` accepts 0/1/2.
- **Returns:** A pose list, or two nested pose lists for a dual-arm reply.

**10.5** `set_reference_frame(id, rftype)`

- **Function:** Select the base (`rftype=0`) or tool (`1`) frame. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**10.6** `get_reference_frame(id)`

- **Function:** Read the reference frame. `id` accepts 0/1/2.
- **Returns:** `0` base, `1` tool.

**10.7** `set_movement_type(id, move_type)`

- **Function:** Select joint (`move_type=0`) or linear (`1`) motion. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**10.8** `get_movement_type(id)`

- **Function:** Read the motion type. `id` accepts 0/1/2.
- **Returns:** `0` joint, `1` linear.

**10.9** `set_end_type(id, end)`

- **Function:** Select the flange (`end=0`) or tool (`1`) as the endpoint. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**10.10** `get_end_type(id)`

- **Function:** Read the endpoint type. `id` accepts 0/1/2.
- **Returns:** `0` flange, `1` tool.

**10.11** `write_base_coords(id, coords, speed)`

- **Function:** Move to a pose in the base frame at `speed` 1–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**10.12** `write_base_coord(id, axis, coord, speed)`

- **Function:** Set base axis `axis` (1–6) to `coord` at `speed` 1–100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

**10.13** `base_to_single_coords(base_coords, arm)`

- **Function:** Convert a base pose to the left (`arm=0`) or right (`arm=1`) arm frame.
- **Returns:** Pose list in the selected arm frame.

**10.14** `get_base_coord(id)`

- **Function:** Read one arm’s pose in the base frame. `id` accepts 1/2.
- **Returns:** Six-element pose list.

**10.15** `get_base_coords(*args)`

- **Function:** Call `get_base_coords()` to read both arms or `get_base_coords(coords, arm)` to convert a pose for the left (`arm=0`) or right (`arm=1`) arm.
- **Returns:** A list of two poses for both arms, or one pose list for a single conversion.

### 11. Speed and acceleration planning

**11.1** `get_plan_speed(id=0)`

- **Function:** Read planning speeds. `id` accepts 0/1/2/3.
- **Returns:** List `[linear speed, joint speed]`.

**11.2** `set_plan_speed(id, speed)`

- **Function:** Set planning `speed` from 0 to 100. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**11.3** `get_plan_acceleration(id=0)`

- **Function:** Read planning acceleration. `id` accepts 0/1/2/3.
- **Returns:** List of planning acceleration values.

**11.4** `set_plan_acceleration(id, acceleration)`

- **Function:** Set planning `acceleration` from 0 to 100. `id` accepts 0/1/2/3.
- **Returns:** `None`. Does not wait for a reply.

**11.5** `get_acceleration(id)`

- **Function:** Read the current acceleration. `id` accepts 1/2.
- **Returns:** List of acceleration values.

**11.6** `set_acceleration(id, acc)`

- **Function:** Set acceleration `acc` from 1 to 100. `id` accepts 1/2.
- **Returns:** `None`. Does not wait for a reply.

### 12. Collision detection

**12.1** `set_joint_current(id, joint_id, current)`

- **Function:** Set the collision detection current for the specified joint. `id` accepts 0/1/2.
- **Returns:** `None`. Does not wait for a reply.

**12.2** `get_joint_current(id, joint_id)`

- **Function:** Read the collision detection current setting for a joint. `id` accepts 0/1/2.
- **Returns:** List of current values reported by the device.

**12.3** `collision_switch(state)`

- **Function:** Disable (`state=0`) or enable (`state=1`) collision detection.
- **Returns:** `None`. Does not wait for a reply.

**12.4** `collision(left_angles, right_angles)`

- **Function:** Check the two sets of six joint angles for collisions.
- **Returns:** List of floats, each raw reply value divided by 10.

**12.5** `is_collision_on()`

- **Function:** Check whether collision detection is enabled.
- **Returns:** Status list, `[0]` disabled or `[1]` enabled.
