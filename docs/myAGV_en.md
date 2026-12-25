# myAgv

For myAGV Pi 2023 and myAGV JN 2023. In the example, `agv` is a connected `MyAgv` instance.

<details>
<summary>API index</summary>

- [`set_led(mode, r, g, b)`](#set_ledmode-r-g-b)
- [`set_led_mode(mode)`](#set_led_modemode)
- [`get_firmware_version()`](#get_firmware_version)
- [`set_gyro_state(state=1)`](#set_gyro_statestate1)
- [`get_gyro_state()`](#get_gyro_state)
- [`set_auto_report_state(state)`](#set_auto_report_statestate)
- [`get_auto_report_state()`](#get_auto_report_state)
- [`get_mcu_info()`](#get_mcu_info)
- [`go_ahead(speed, timeout=5)`](#go_aheadspeed-timeout5)
- [`retreat(speed, timeout=5)`](#retreatspeed-timeout5)
- [`pan_left(speed, timeout=5)`](#pan_leftspeed-timeout5)
- [`pan_right(speed, timeout=5)`](#pan_rightspeed-timeout5)
- [`clockwise_rotation(speed, timeout=5)`](#clockwise_rotationspeed-timeout5)
- [`counterclockwise_rotation(speed, timeout=5)`](#counterclockwise_rotationspeed-timeout5)
- [`stop()`](#stop)
- [`restore()`](#restore)

</details>

## set_led(mode, r, g, b)

Set the LED color and blink pattern. Call `set_led_mode(1)` first to display a custom color.

- `mode` (`int`) selects steady light (`1`) or blinking (`2`).
- `r`, `g` and `b` are the red, green and blue intensities. Each is an integer from 0 to 255.

- **Returns** `None`. The method sends the command without waiting for a reply.

## set_led_mode(mode)

Select the LED display mode. Set `mode` (`int`) to `0` for battery level (default) or `1` for custom colors. The setting resets to the default after power loss.

- **Returns** `None`. The method sends the command without waiting for a reply.

## get_firmware_version()

Read the firmware version.

- **Returns** Firmware version (`float`), e.g. `1.2` for a raw value of `12`. Returns `None` if no valid data is received.

## set_gyro_state(state=1)

Set `state` (`int`) to `1` to enable gyroscope calibration (default) or `0` to disable it. The setting persists after power loss.

- **Returns** `None`. The method sends the command without waiting for a reply.

## get_gyro_state()

Check whether gyroscope calibration is enabled.

- **Returns** `1` if enabled or `0` if disabled. Returns `None` if no valid data is received.

## set_auto_report_state(state)

Set `state` (`int`) to `1` to enable automatic MCU reports or `0` to disable them. Firmware V1.2 disables reporting by default.

- **Returns** `None`. The method sends the command without waiting for a reply.

## get_auto_report_state()

Check whether the MCU sends reports automatically.

- **Returns** `1` if enabled or `0` if disabled. Returns `None` if no valid data is received.

## get_mcu_info()

Wait for one report from the MCU. On firmware V1.2, call `set_auto_report_state(1)` first to enable reporting.

- **Returns** A 16-item list for a 29-byte V1.0 frame or a 29-item list for a 45-byte extended frame (V1.1 and later). Returns `None` if no valid data is received.

Indices start at 0. Only extended frames include indices 16 through 28.

| List index | Meaning |
|---|---|
| 0–2 | Raw forward/backward, lateral and rotational speed values |
| 3–5 | Acceleration (ax, ay, az) |
| 6–8 | Angular velocity (wx, wy, wz) |
| 9 | Battery status bit string, detailed below |
| 10–11 | Battery 1 and 2 voltages (V) |
| 12–15 | Current readings for motors 1 through 4 |
| 16–18 | Roll, pitch and yaw |
| 19 | Battery status, `0` normal, `1` abnormal |
| 20 | MPU status, `0` normal, `1` abnormal |
| 21–24 | Stall flags for motors 1 through 4, `0` normal, `1` stalled |
| 25–28 | Encoder 1 through 4 status, `0` normal, `1` abnormal |

> The Python library divides raw orientation angles by 1000. The protocol specifies division by 100. Verify the firmware scale before using indices 16 through 18 because the values differ by a factor of 10.

The six least significant bits of `data[9]` run from bit5 to bit0, left to right. A `1` indicates the condition below. A `0` means the device is disconnected or the indicator is off.

| Bit | Meaning when set to `1` |
|---|---|
| bit5 | Battery 2 inserted |
| bit4 | Battery 1 inserted |
| bit3 | Power adapter connected |
| bit2 | Charging dock connected |
| bit1 | Battery 2 charging indicator on |
| bit0 | Battery 1 charging indicator on |

```python
agv.set_auto_report_state(1)
data = agv.get_mcu_info()
if data is not None:
    battery_status, voltage_1, voltage_2 = data[9:12]
    motor_currents = data[12:16]
```

## go_ahead(speed, timeout=5)

Move forward.

- `speed` (`int`) ranges from 1 to 127. Higher values mean faster motion.
- `timeout` is the motion duration in seconds (default 5). The method calls `stop()` when the duration expires.

- **Returns** `None`. The call blocks until the motion control loop ends.

## retreat(speed, timeout=5)

Move backward.

- `speed` (`int`) ranges from 1 to 127. Higher values mean faster motion.
- `timeout` is the motion duration in seconds (default 5). The method calls `stop()` when the duration expires.

- **Returns** `None`. The call blocks until the motion control loop ends.

## pan_left(speed, timeout=5)

Move sideways to the left.

- `speed` (`int`) ranges from 1 to 127. Higher values mean faster motion.
- `timeout` is the motion duration in seconds (default 5). The method calls `stop()` when the duration expires.

- **Returns** `None`. The call blocks until the motion control loop ends.

## pan_right(speed, timeout=5)

Move sideways to the right.

- `speed` (`int`) ranges from 1 to 127. Higher values mean faster motion.
- `timeout` is the motion duration in seconds (default 5). The method calls `stop()` when the duration expires.

- **Returns** `None`. The call blocks until the motion control loop ends.

## clockwise_rotation(speed, timeout=5)

Rotate clockwise.

- `speed` (`int`) ranges from 1 to 127. Higher values mean faster motion.
- `timeout` is the motion duration in seconds (default 5). The method calls `stop()` when the duration expires.

- **Returns** `None`. The call blocks until the motion control loop ends.

## counterclockwise_rotation(speed, timeout=5)

Rotate counterclockwise.

- `speed` (`int`) ranges from 1 to 127. Higher values mean faster motion.
- `timeout` is the motion duration in seconds (default 5). The method calls `stop()` when the duration expires.

- **Returns** `None`. The call blocks until the motion control loop ends.

## stop()

Send a stop command and end the current motion control loop.

- **Returns** `None`. The method sends the command without waiting for a reply.

## restore()

Send a motor stall recovery command.

- **Returns** `None`. The method sends the command without waiting for a reply.
