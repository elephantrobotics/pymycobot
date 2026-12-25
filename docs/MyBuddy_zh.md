# myBuddy 280

以下接口适用于串口类 `MyBuddy` 和 Socket 类 `MyBuddySocket`。第 8 节仅适用于 Socket，第 9 节仅适用于串口类。

```python
from pymycobot import MyBuddy

mb = MyBuddy("/dev/ttyACM0", 115200)
print(mb.get_angles(1))
```

- `id` 和 `ids` 的取值见各接口。0 表示全部，1 左臂，2 右臂，3 腰部。坐标转换的 `arm` 单独编号。
- 单臂关节号和舵机号通常为 1–6。角度单位为度，弧度接口除外。位姿为 `[x, y, z, rx, ry, rz]`，前三项单位为毫米，后三项为度，轴号依次为 1–6。
- 除另有说明外，查询未收到匹配回包时返回 `None`。单值查询解析到空列表时可能返回 `-1`。无需回包的写入方法返回 `None`，不代表运动已完成。

### 1. 电源、状态与错误

**1.1** `power_on(id=0)`

- **功能：** 给所选部位上电。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**1.2** `power_off(id=0)`

- **功能：** 给所选部位断电。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**1.3** `is_power_on(id=0)`

- **功能：** 查询电源状态。`id` 取 0/1/2/3。
- **返回值：** `1` 已上电，`0` 已断电。

**1.4** `is_controller_connected(id=0)`

- **功能：** 查询控制器连接状态。`id` 取 0/1/2/3。
- **返回值：** `1` 已连接，`0` 未连接。

**1.5** `get_system_version()`

- **功能：** 读取系统版本。
- **返回值：** 设备返回的版本值（`int`）。

**1.6** `read_next_error(id=0)`

- **功能：** 读取下一条错误记录。`id` 取 0/1/2/3。
- **返回值：** 解码后的列表。按位解析时，`0` 表示无错误，异常项为错误位编号列表。

**1.7** `get_error_information(ids=0)`

- **功能：** 查询运动错误。`ids=0` 表示全部。`ids` 取 0/1/2/3。
- **返回值：** 错误码列表。`0` 无错误，`1–6` 关节超限，`16–19` 碰撞保护，`32` 逆解失败，`33–34` 直线运动无相邻解。

**1.8** `clear_error_information(ids=0)`

- **功能：** 清除运动错误记录。`ids=0` 表示全部。`ids` 取 0/1/2/3。
- **返回值：** 设备应答数据列表。

**1.9** `release_all_servos(id=0)`

- **功能：** 释放所选部位的全部舵机。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**1.10** `release_servo(id, servo_id)`

- **功能：** 释放指定舵机。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**1.11** `set_free_mode(id, value)`

- **功能：** 设置自由移动模式。`value` 为 `1` 时开启，为 `0` 时关闭。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**1.12** `is_free_mode(id)`

- **功能：** 查询自由移动模式。`id` 取 0/1/2/3。
- **返回值：** `1` 开启，`0` 关闭，无数据时返回 `-1`。

**1.13** `set_fresh_mode(id, mode)`

- **功能：** 设置指令刷新模式。`mode=0` 按队列顺序执行，`1` 优先执行最新指令。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**1.14** `get_fresh_mode(id)`

- **功能：** 查询指令刷新模式。`id` 取 1/2。
- **返回值：** `0` 队列模式，`1` 最新指令优先。

### 2. 运动状态与关节限位

**2.1** `pause(id)`

- **功能：** 暂停所选部位的运动。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**2.2** `resume(id)`

- **功能：** 恢复已暂停的运动。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**2.3** `stop(id)`

- **功能：** 停止运动。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**2.4** `is_paused(id)`

- **功能：** 查询运动是否暂停。`id` 取 0/1/2/3。
- **返回值：** `1` 已暂停，`0` 未暂停。

**2.5** `is_moving(id)`

- **功能：** 查询运动状态。`id` 取 0/1/2/3。
- **返回值：** `1` 运动中，`0` 静止。

**2.6** `get_speed(id)`

- **功能：** 读取速度设置。`id` 取 1/2/3。
- **返回值：** 速度值（`int`）。

**2.7** `set_speed(id, speed)`

- **功能：** 设置速度，`speed` 为 0–100。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**2.8** `get_joint_min_angle(id, joint_id)`

- **功能：** 读取关节角度下限。`id` 取 1/2/3。
- **返回值：** 角度下限（`float`，度）。

**2.9** `get_joint_max_angle(id, joint_id)`

- **功能：** 读取关节角度上限。`id` 取 1/2/3。
- **返回值：** 角度上限（`float`，度）。

**2.10** `set_joint_min(id, joint_id, angle)`

- **功能：** 设置关节角度下限，`angle` 为 0–180°。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**2.11** `set_joint_max(id, joint_id, angle)`

- **功能：** 设置关节角度上限，`angle` 为 0–180°。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**2.12** `joint_brake(id, joint_id)`

- **功能：** 制动指定关节。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

### 3. 关节与坐标运动

**3.1** `get_angle(id, joint_id)`

- **功能：** 读取单个关节角度。`joint_id=7` 表示夹爪。`id` 取 0/1/2/3。
- **返回值：** 角度（`float`，度）。

**3.2** `get_angles(id)`

- **功能：** 读取单臂所有关节角度。`id` 取 1/2。
- **返回值：** 角度列表（`list[float]`，度）。

**3.3** `send_angle(id, joint, angle, speed)`

- **功能：** 控制单个关节。`joint` 为 1–6，`angle` 为目标角度，`speed` 为 1–100。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**3.4** `send_angles(id, degrees, speed)`

- **功能：** 将单臂六个关节移动到 `degrees` 指定的六个角度，`speed` 为 1–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**3.5** `send_angles_auto(id, degrees, _time)`

- **功能：** 按时间参数发送六个关节角度。`_time` 取 1–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**3.6** `get_radians(id)`

- **功能：** 以弧度读取单臂关节角度。`id` 取 1/2。
- **返回值：** 弧度列表（`list[float]`），保留三位小数。

**3.7** `send_radians(id, radians, speed)`

- **功能：** 发送六个弧度值，`speed` 为 0–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**3.8** `get_coord(id, joint_id)`

- **功能：** 读取由 `joint_id` 指定的单个坐标分量。`id` 取 0/1/2/3。
- **返回值：** 位置或姿态角（`float`），腰部返回角度。

**3.9** `get_coords(id)`

- **功能：** 读取单臂末端位姿。`id` 取 1/2。
- **返回值：** 六元素位姿列表。

**3.10** `send_coord(id, coord, data, speed)`

- **功能：** 设置坐标轴 `coord`（1–6）的目标值 `data`，`speed` 为 0–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**3.11** `send_coords(id, coords, speed, mode)`

- **功能：** 发送目标位姿，`speed` 为 0–100。`mode` 取 `0` 关节运动、`1` 直线运动或 `2` 圆弧运动。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**3.12** `is_in_position(id, data, mode)`

- **功能：** 检查是否到位。`mode=0` 检查角度，`1` 检查位姿。`data` 为单臂六个值、腰部单值列表或整体 `[左臂列表, 右臂列表, [腰部值]]`。`id` 取 0/1/2/3。
- **返回值：** `1` 已到位，`0` 未到位，`-1` 错误。

**3.13** `sync_send_angles(id, degrees, speed, timeout=15)`

- **功能：** 发送六个目标角度（速度 0–100）并轮询到位状态。`timeout` 为超时秒数。`id` 取 1/2。
- **返回值：** 到位或超时均返回 `self`，需要确认时再调用 `is_in_position(id, degrees, 0)`。

**3.14** `sync_send_coords(id, coords, speed, mode=0, timeout=15)`

- **功能：** 发送目标位姿并轮询到位状态。速度和模式同 `send_coords()`，`timeout` 单位为秒。`id` 取 1/2。
- **返回值：** 到位或超时均返回 `self`，可用 `is_in_position(id, coords, 1)` 确认。

**3.15** `wait(t)`

- **功能：** 让当前 Python 线程等待 `t` 秒（非负），不会暂停机器人运动。
- **返回值：** 当前实例 `self`，支持链式调用。

### 4. JOG 点动

**4.1** `jog_absolute(id, joint_id, angle, speed)`

- **功能：** 点动至目标角度，`speed` 为 0–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**4.2** `jog_angle(id, joint_id, direction, speed)`

- **功能：** 连续点动单个关节。`direction` 为 `0` 减小、`1` 增大，`speed` 为 0–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**4.3** `jog_coord(id, coord_id, direction, speed)`

- **功能：** 连续点动坐标轴 `coord_id`（1–6）。`direction` 为 `0` 负向、`1` 正向，`speed` 为 0–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**4.4** `jog_inc_coord(axis, increment, speed)`

- **功能：** 双臂协调步进。`axis` 为 1–6，`increment` 为位移或角度增量，`speed` 为 1–100。
- **返回值：** `None`，不等待回包。

**4.5** `jog_increment(id, joint_id, increment, speed)`

- **功能：** 单关节按 `increment` 步进，`speed` 为 1–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**4.6** `jog_stop(id)`

- **功能：** 停止指定机械臂的点动。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

### 5. 舵机与编码器

**5.1** `focus_servo(id, servo_id)`

- **功能：** 给指定舵机上电。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**5.2** `is_servo_enable(id, servo_id)`

- **功能：** 查询单个舵机的使能状态。`id` 取 1/2/3。
- **返回值：** `1` 已使能，`0` 未使能。

**5.3** `is_all_servo_enable(id)`

- **功能：** 检查所选部位的舵机是否全部使能。`id` 取 1/2/3。
- **返回值：** `1` 全部使能，`0` 未全部使能。

**5.4** `set_servo_calibration(id, servo_no)`

- **功能：** 将指定舵机的当前位置设为零位。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**5.5** `get_servo_data(id, servo_no, data_id)`

- **功能：** 读取舵机寄存器 `data_id`。`id` 取 1/2/3。
- **返回值：** 寄存器值（`int`），含义由地址决定。

**5.6** `set_servo_data(id, servo_no, data_id, value)`

- **功能：** 向寄存器 `data_id` 写入 `value`。请先核对该地址的取值范围和写入权限。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**5.7** `get_servo_speeds(id)`

- **功能：** 读取单臂各关节的速度。`id` 取 1/2。
- **返回值：** 速度列表（步/秒）。

**5.8** `get_servo_status(id)`

- **功能：** 读取舵机状态。`id` 取 1/2/3。
- **返回值：** 状态列表。`0` 表示正常，异常项为从 0 开始的错误位编号列表，例如 `[1, 3]`。

**5.9** `get_servo_temps(id)`

- **功能：** 读取各舵机温度。`id` 取 1/2/3。
- **返回值：** 温度列表（°C）。

**5.10** `get_servo_voltages(id)`

- **功能：** 读取各舵机电压。`id` 取 1/2/3。
- **返回值：** 电压列表（`list[float]`，V），原始值除以 10。

**5.11** `get_encoder(id, joint_id)`

- **功能：** 读取一个关节的编码器值。`id` 取 1/2/3。
- **返回值：** 编码器值（`int`）。

**5.12** `get_encoders(id)`

- **功能：** 读取编码器数据。`id` 取 0/1/2。
- **返回值：** 单臂返回编码器列表，`id=0` 时还包含速度数据。

**5.13** `set_encoder(id, joint_id, encoder, speed)`

- **功能：** 以指定速度将单关节移动到编码器目标值 `encoder`。`id` 取 1/2/3。
- **返回值：** `None`，不等待回包。

**5.14** `set_encoders(id, encoders, speed)`

- **功能：** 单臂传入六个编码器目标值和速度。`id=0` 时，`encoders` 与 `speed` 均按左臂 7 项、右臂 7 项、腰部 1 项排列。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**5.15** `set_encoders_drag(id, encoders, speeds)`

- **功能：** 发送单臂六个编码器目标值和对应的速度列表。速度可由 `get_servo_speeds(id)` 读取。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

### 6. Atom 末端 IO

**6.1** `set_tool_pin_mode(id, pin_no, pin_mode)`

- **功能：** 设置末端引脚 `pin_no`（1–5）。`pin_mode` 为 `0` 输入、`1` 输出。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**6.2** `set_tool_digital_output(id, pin_no, pin_signal)`

- **功能：** 设置引脚 1–5 的输出。`pin_signal` 为 `0` 低电平、`1` 高电平。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**6.3** `get_tool_digital_input(id, pin_no)`

- **功能：** 读取末端引脚 1–5 的电平。`id` 取 1/2。
- **返回值：** `0` 低电平，`1` 高电平。

**6.4** `set_tool_pwm_output(id, channel, frequency, pin_val)`

- **功能：** 设置通道 `channel`（1–5）。`frequency` 为 `0`（1 MHz）或 `1`（10 MHz），`pin_val` 为占空比（0–100%）。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**6.5** `set_tool_color(id, r=0, g=0, b=0)`

- **功能：** 设置末端灯颜色。`r`、`g`、`b` 各为 0–255 的整数。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

### 7. 夹爪

**7.1** `get_gripper_value(id)`

- **功能：** 读取夹爪开合值。`id` 取 1/2。
- **返回值：** 开合值（`int`）。

**7.2** `is_gripper_moving(id)`

- **功能：** 查询夹爪是否正在运动。`id` 取 1/2。
- **返回值：** `1` 运动中，`0` 静止。

**7.3** `set_gripper_state(id, flag, sp)`

- **功能：** `flag=0` 打开夹爪，`1` 闭合。`sp` 为速度（1–100）。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**7.4** `set_gripper_value(id, value, speed)`

- **功能：** 设置开合值 `value` 和速度 `speed`，两者范围均为 0–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**7.5** `set_gripper_calibration(id)`

- **功能：** 将夹爪当前位置标定为零位，编码器值设为 2048。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

### 8. Socket 连接与远程 GPIO

```python
from pymycobot import MyBuddySocket

mst = MyBuddySocket("192.168.0.1", 9000)
mst.connect("/dev/ttyACM0", "115200")
print(mst.get_angles(1))
```

**8.1** `connect(serialport='/dev/ttyAMA0', baudrate='1000000', timeout='0.1')`

- **功能：** 将串口路径、波特率和超时秒数发送给服务端，均使用字符串。
- **返回值：** `None`，不等待回包。

**8.2** `set_gpio_mode(mode)`

- **功能：** 选择服务端引脚编号方式，`mode` 为 `"BCM"` 或 `"BOARD"`。
- **返回值：** `None`，不等待回包。

**8.3** `set_gpio_out(pin_no, mode)`

- **功能：** 设置远程引脚方向。`mode` 为 `"in"` 或 `"out"`。
- **返回值：** `None`，不等待回包。

**8.4** `set_gpio_output(pin_no, state)`

- **功能：** 设置远程引脚电平。`state` 为 `0` 或 `1`。
- **返回值：** `None`，不等待回包。

**8.5** `get_gpio_in(pin_no)`

- **功能：** 读取远程引脚电平。
- **返回值：** `0` 低电平，`1` 高电平。

### 9. 本地树莓派 GPIO 与 I²C

本地 GPIO 需要 `RPi.GPIO`。先调用 `set_gpio_init_mode(0)` 初始化 BCM 模式，再用 `set_gpio_setup()` 设置方向。以下 `pin_no` 均使用底座 IO 编号 1–16，库会自动转换。

**9.1** `set_gpio_init_mode(mode=1)`

- **功能：** 初始化 `RPi.GPIO`。`mode=0` 使用 BCM 编号，`mode=1` 使用 BOARD 物理编号（默认）。
- **返回值：** `None`。

**9.2** `base_io_to_gpio(pin)`

- **功能：** 转换底座 IO 号（1–16）或 `SCL0`、`SDA0`、`SCL1`、`SDA1`。
- **返回值：** 当前模式下的引脚编号。初始化前按 BCM 转换，无效编号返回 `None`。

**9.3** `set_gpio_setup(pin_no, mode)`

- **功能：** 设置底座 IO 方向。`mode=0` 为输入，`1` 为输出。
- **返回值：** `None`。

**9.4** `set_gpio_output(pin_no, v)`

- **功能：** 设置底座 IO 电平。`v=0` 为低，`1` 为高。
- **返回值：** `None`。

**9.5** `get_gpio_input(pin_no)`

- **功能：** 读取底座输入引脚。
- **返回值：** `0` 低电平，`1` 高电平。

**9.6** `set_gpio_pwm_start(pin_no, freq=0.5, dc=0.5)`

- **功能：** 在已设为输出的引脚上启动 PWM。`freq` 为频率（Hz），`dc` 为占空比（0–100%）。
- **返回值：** `None`。

**9.7** `set_gpio_pwm_change_dc(dc)`

- **功能：** 调整已启动 PWM 的占空比（0–100%）。
- **返回值：** `None`。

**9.8** `set_gpio_pwm_change_freq(freq)`

- **功能：** 调整已启动 PWM 的频率（Hz）。
- **返回值：** `None`。

**9.9** `set_gpio_pwm_stop()`

- **功能：** 停止当前 PWM。
- **返回值：** `None`。

**9.10** `set_gpio_clearup(pin_no=None)`

- **功能：** 清理指定底座引脚。省略 `pin_no` 时清理当前程序使用的全部 GPIO。
- **返回值：** `None`。无效编号会抛出 `ValueError`。

**9.11** `set_iic_init(IIC_NO)`

- **功能：** 通过 `smbus2` 打开由 `IIC_NO` 指定的 I²C 总线（0 或 1）。
- **返回值：** `SMBus` 实例。

### 10. 坐标变换

**10.1** `set_tool_reference(id, coords)`

- **功能：** 设置工具坐标系的参考位姿。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**10.2** `get_tool_reference(id)`

- **功能：** 读取工具参考位姿。`id` 取 0/1/2。
- **返回值：** 单臂位姿列表，双臂回包为两个位姿列表。

**10.3** `set_world_reference(id, coords)`

- **功能：** 设置世界坐标系的参考位姿。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**10.4** `get_world_reference(id)`

- **功能：** 读取世界参考位姿。`id` 取 0/1/2。
- **返回值：** 单臂位姿列表，双臂回包为两个位姿列表。

**10.5** `set_reference_frame(id, rftype)`

- **功能：** 选择参考系。`rftype=0` 为基坐标系，`1` 为工具坐标系。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**10.6** `get_reference_frame(id)`

- **功能：** 读取当前参考系。`id` 取 0/1/2。
- **返回值：** `0` 基坐标系，`1` 工具坐标系。

**10.7** `set_movement_type(id, move_type)`

- **功能：** 设置运动方式。`move_type=0` 为关节运动，`1` 为直线运动。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**10.8** `get_movement_type(id)`

- **功能：** 查询运动方式。`id` 取 0/1/2。
- **返回值：** `0` 关节运动，`1` 直线运动。

**10.9** `set_end_type(id, end)`

- **功能：** 选择末端。`end=0` 为法兰，`1` 为工具。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**10.10** `get_end_type(id)`

- **功能：** 读取末端类型。`id` 取 0/1/2。
- **返回值：** `0` 法兰，`1` 工具。

**10.11** `write_base_coords(id, coords, speed)`

- **功能：** 在基坐标系中移动至目标位姿，`speed` 为 1–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**10.12** `write_base_coord(id, axis, coord, speed)`

- **功能：** 设置基坐标系中轴 `axis`（1–6）的目标值 `coord`，`speed` 为 1–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

**10.13** `base_to_single_coords(base_coords, arm)`

- **功能：** 将基坐标位姿转换到单臂坐标系。`arm=0` 选左臂，`1` 选右臂。
- **返回值：** 单臂位姿列表。

**10.14** `get_base_coord(id)`

- **功能：** 读取单臂在基坐标系中的位姿。`id` 取 1/2。
- **返回值：** 六元素位姿列表。

**10.15** `get_base_coords(*args)`

- **功能：** 调用 `get_base_coords()` 读取双臂当前基坐标位姿，或调用 `get_base_coords(coords, arm)` 转换指定位姿（`arm=0` 左臂，`1` 右臂）。
- **返回值：** 双臂返回两个位姿组成的列表，单臂转换返回一个位姿列表。

### 11. 速度与加速度规划

**11.1** `get_plan_speed(id=0)`

- **功能：** 读取规划速度。`id` 取 0/1/2/3。
- **返回值：** 列表 `[直线运动速度, 关节运动速度]`。

**11.2** `set_plan_speed(id, speed)`

- **功能：** 设置规划速度，`speed` 为 0–100。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**11.3** `get_plan_acceleration(id=0)`

- **功能：** 读取规划加速度。`id` 取 0/1/2/3。
- **返回值：** 规划加速度列表。

**11.4** `set_plan_acceleration(id, acceleration)`

- **功能：** 设置规划加速度，`acceleration` 为 0–100。`id` 取 0/1/2/3。
- **返回值：** `None`，不等待回包。

**11.5** `get_acceleration(id)`

- **功能：** 读取当前加速度。`id` 取 1/2。
- **返回值：** 加速度数据列表。

**11.6** `set_acceleration(id, acc)`

- **功能：** 设置加速度，`acc` 为 1–100。`id` 取 1/2。
- **返回值：** `None`，不等待回包。

### 12. 碰撞检测

**12.1** `set_joint_current(id, joint_id, current)`

- **功能：** 设置指定关节的碰撞检测电流值 `current`。`id` 取 0/1/2。
- **返回值：** `None`，不等待回包。

**12.2** `get_joint_current(id, joint_id)`

- **功能：** 读取指定关节的碰撞检测电流设置。`id` 取 0/1/2。
- **返回值：** 设备返回的电流数据列表。

**12.3** `collision_switch(state)`

- **功能：** 开关碰撞检测。`state=0` 关闭，`1` 开启。
- **返回值：** `None`，不等待回包。

**12.4** `collision(left_angles, right_angles)`

- **功能：** 对左右臂的两组六关节角度进行碰撞检测。
- **返回值：** 浮点数列表，回包中每个原始值除以 10。

**12.5** `is_collision_on()`

- **功能：** 查询碰撞检测开关状态。
- **返回值：** 状态列表，`[0]` 表示关闭，`[1]` 表示开启。
