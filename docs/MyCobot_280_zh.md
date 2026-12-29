# MyCobot 280

[toc]

## Python API使用说明

API（Application Programming Interface）又称应用程序编程接口函数，是预先定义好的函数，使用以下函数接口时，请在一开始就导入我们的API库，输入如下代码，否则无法运行成功：

```python
# 示例
from pymycobot import MyCobot280

mc = MyCobot280('COM3')

# 获取所有关节当前的角度
angles = mc.get_angles()
print(angles)

# 将 1关节移动到 40，速度设置为 20
mc.send_angle(1, 40, 20)
```

### Arduino UNO R4 WiFi

使用 UNO R4 WiFi 底座（固件 V1.0.0 起）时，传入 `uno_r4=True` 以启用 R4 的底座 IO 引脚校验。省略该参数或传入 `False` 时默认按 M5 校验。该参数仅影响 A0～A3 的引脚校验，不改变通信、配网或运动控制逻辑，不能与 `unoq_bridge=True` 同时启用。

USB 串口默认波特率为 115200。以下两种连接任选其一，串口号或 IP 地址按实际情况填写。

```python
from pymycobot import MyCobot280, MyCobot280Socket

mc = MyCobot280("COM3", uno_r4=True)
# mc = MyCobot280Socket("192.168.1.100", 9000, uno_r4=True)
print(mc.get_basic_version())         # 1.0
print(mc.get_basic_modify_version())  # 0
print(mc.get_basic_io_mode(14))       # [14, 255]
```

R4 连接 2.4 GHz WiFi，电脑需与底座在同一局域网。未连接时 LED 点阵显示 OK，连接后滚动显示 IP。默认 TCP 端口为 9000，同时只接受一个 TCP 客户端。USB 和 TCP 可并用，回包通过发出指令的连接返回。

R4 不支持 M5 的 TOF、通用 I2C、LCD 和物理按键功能。`get_tof_distance()`、`get_i2c_data()`、`set_i2c_data()` 仅适用于 M5，请勿在 R4 上调用。

### Arduino UNO Q 连接方式

myCobot 280 搭配 Arduino UNO Q 使用时，可以根据 Python 程序运行的位置选择实例化方式。

| Python 运行位置 | 推荐类 | 通信路径 |
| --- | --- | --- |
| PC / 上位机 | `MyCobot280Socket` | PC TCP -> UNO Q socket 服务端 -> `XferBridgeMsg` -> 固件 |
| UNO Q Debian / App Lab | `MyCobot280` | Python Bridge RPC -> `XferBridgeMsg` -> 固件 |

UNO Q 固件侧不直接实例化 `pymycobot`。固件侧只需要实现 `XferBridgeMsg`，Python 程序运行在 PC 或 UNO Q Linux/App Lab 环境中。

#### UNO Q Debian / App Lab 本机控制

Python 程序运行在 UNO Q 的 Debian 或 App Lab 环境中时，可以使用 Bridge RPC 通信模式：

```python
from pymycobot import MyCobot280

mc = MyCobot280(unoq_bridge=True)

print(mc.get_system_version())
print(mc.get_angles())
mc.send_angle(5, 0, 60)
```

- `unoq_bridge=True` 时不打开、不检查 `/dev/mycobot` 串口设备。
- `baudrate` 可以不传，默认使用 `1000000`；需要覆盖默认值时再显式传入。
- `timeout` 的单位为秒，会转换成 Bridge RPC 的毫秒超时。
- 该模式依赖 UNO Q 环境中的 `arduino.app_utils.Bridge`，普通 PC 环境未安装该模块时不能启用。
- 固件侧需要提供 `XferBridgeMsg(frame_hex, timeout_ms, baudrate)` 方法，并透明透传 myCobot 协议帧。
- 固件返回 `FE FE 03 5B 01 FA` 表示超时，返回 `FE FE 03 5B 02 FA` 表示残包。开启 `debug=True` 时会在日志中显示 `_bridge_error` 和原始帧。

实例化时通常只需要传入 `unoq_bridge=True`。在 Bridge 模式下，`port` 参数仅用于兼容旧代码，不会访问实际串口设备。

#### PC 远程 TCP 控制 UNO Q

Python 程序运行在 PC 上、机械臂连接到 UNO Q 时，建议在 UNO Q 上启动 socket 服务端，然后 PC 端使用 `MyCobot280Socket`：

```python
from pymycobot import MyCobot280Socket

mc = MyCobot280Socket("192.168.1.218", 9000, timeout=1.0)

print(mc.get_angles())
mc.send_angle(5, 0, 60)
```

新版 UNO Q socket 服务端示例为 [Server_280_UNOQ.py](../demo/Server_280_UNOQ.py)。服务端内部通过 `XferBridgeMsg` 与固件通信，PC 端仍然收发原始 myCobot 协议帧，因此上层 API 与普通 `MyCobot280Socket` 用法保持一致。

TCP 模式下，固件超时或残包也会由 UNO Q socket 服务端记录为 `_bridge_error`，并保留原始错误帧，便于现场排查。

### 1. 系统状态

#### `get_modify_version()`

- **功能:** 检查机器人更正版本
- **返回值：** 更正版本号

#### `clear_queue()`

- **功能:** 清空队列数据
- **返回值：** 1

#### `check_async_or_sync()`

- **功能:** 检查当前为同步还是异步
- **返回值：** 
  - `1`: 同步
  - `0`: 异步
  
#### `get_system_version()`

- **功能:** 获取机器主控版本（atom固件版本）
- **返回值：** 固件版本号

#### `get_basic_version()`

- **功能:** 获取 M5 或 UNO R4 WiFi 底座固件版本
- **返回值：** `float` 固件版本

#### `get_basic_modify_version()`

- **功能:** 获取 basic 固件修改版本
- **返回值：** `int` 修改版本号。读取失败时返回 `-1`

#### `get_error_information()`

- **功能:** 获取机器人错误信息

- **返回值：** 
  - 0：无错误信息。
  - 1～6：对应关节超出极限位置。
  - 16～19：碰撞保护。
  - 32：运动学逆解无解。
  - 33～34：直线运动无相邻解。

#### `clear_error_information()`

- **功能:** 清除机器人错误信息

#### `get_reboot_count()`

- **功能:** 获取机器重启次数（从烧录固件后开始计算）
- **返回值：** `int` 重启次数

### 2. 机器人整体运行状态

#### `power_on()`

- **功能:** atom 打开通信（默认打开）
- **返回值:**
  - `1` - 上电完成

#### `power_off()`

- **功能:** 机械臂掉电

- **返回值:**
  - `1` - 掉电完成.

#### `is_power_on()`

- **功能:** 判断机械臂是否上电

- **返回值:**
  - `1`: 上电
  - `0`: 掉电
  - `-1`: 错误

#### `release_all_servos()`

- **功能：** 放松所有机械臂关节
- **参数**：`data`（可选）：关节放松方式，默认为阻尼模式，若提供 `data`参数可指定为非阻尼模式（1-Undamping）。
- **返回值：**
- `1` - 释放完成。

#### `focus_servo(servo_id)`

- **功能:** 单个舵机上电

- **参数:**
- `servo_id:` int, 1-6

- **返回值:**
- `1`: complete

#### `read_next_error()`

- **功能：** 机器人错误检测

- **返回值：** list len 6
- `0`: 无异常
- `1`: 通讯断开
- `2`: 通讯不稳定
- `3`: 伺服异常
  
#### `get_fresh_mode()`

- **功能:** 查询运动模式

- **返回值:** 
- `0`: 插补模式
- `1`: 刷新模式

#### `set_fresh_mode()`

- **功能:** 设置刷新模式
  
- **参数:**
- `1`: 总是首先执行最新的命令。
- `0`: 以队列的形式按顺序执行指令。

- **返回值:** 
  - `1`: 完成

#### `set_free_mode()`

- **功能:** 设置自由移动模式
  
- **参数:**
  - `1`: 打开自由移动模式
  - `0`: 关闭自由移动模式

- **返回值:** 
  - `1`: 完成

#### `is_free_mode()`

- **功能:** 检测是否为自由移动模式

- **返回值:** 
  - `1`: 自由移动模式
  - `0`: 非自由移动模式

#### `focus_all_servos()`

- **功能:** 所有舵机上电

- **返回值:**
- `1`: complete

#### `set_vision_mode()`

- **功能:** 设置视觉跟踪模式，限制刷新模式下send_coords的姿态翻转。（仅适用于视觉跟踪功能）
  
- **参数:**
  - `1`: 打开
  - `0`: 关闭

- **返回值:** 
  - `1`: 完成

### 3. MDI运行与操作

#### `get_angles()`

- **功能：** 获取所有关节的度数
- **返回值**：`list`所有度数的浮点列表

#### `get_angles_plan()`

- **功能：** 获取所有关节的规划角度
- **返回值**：`list`所有度数的浮点列表

#### `send_angle(id, degree, speed)`

- **功能：** 向机械臂发送一个关节度数
- **参数：**
  - `id`：关节 id（`genre.Angle`），范围 int 1-6
  - `degree`：度数值（`float`）
    | 关节 Id | 范围 |
    | ---- | ---- |
    | 1 | -168 ~ 168 |
    | 2 | -135 ~ 135 |
    | 3 | -150 ~ 150 |
    | 4 | -145 ~ 145 |
    | 5 | -155 ~ 160 |
    | 6 | -180 ~ 180 |

  - `speed`：机械臂运动速度及范围 1~100
- **Return value:** 
  - `1`: 完成

#### `send_angles(angles, speed)`

- **功能：** 将所有角度发送到机械臂的所有关节
- **参数：**
  - `angles`：度数列表（`List[float]`），长度 6
  - `speed`：（`int`）1 ~ 100
- **Return value:** 
  - `1`: 完成

#### `get_radians()`

- **功能：** 读取六个关节的当前角度，以弧度表示。
- **返回值：** 按关节 1 至 6 排列的弧度列表（`List[float]`），每个值保留三位小数。

#### `send_radians(radians, speed, _async=False)`

- **功能：** 以弧度指定六个关节的目标角度，控制机械臂运动。
- **参数：**
  - `radians`（`List[float]`）：按关节 1 至 6 排列的六个目标值，单位为弧度。
  - `speed`（`int`）：运动速度，范围为 1 ~ 100。
  - `_async`（`bool`）：默认为 `False`。设为 `True` 时异步发送。
- **返回值：** 默认与 `send_angles()` 相同，异步发送时返回 `None`。

#### `go_home()`

- **功能：** 以速度 `10` 将六个关节移动到 0°。
- **调用方式：** 串口类 `MyCobot280` 使用 `go_home()`。Socket 类 `MyCobot280Socket` 使用 `go_home(_async=False)`，可将 `_async` 设为 `True` 异步发送。
- **返回值：** 默认与 `send_angles()` 相同，异步发送时返回 `None`。

#### `get_coords(angles=None)`

- **功能：** 从基于基准的坐标系获取机械臂坐标，支持输入关节角度值求取对应坐标值。
- **参数：**
  - `angles`：角度列表（`List[float]`），长度 6
- **返回值：** 坐标浮点列表：[x, y, z, rx, ry, rz]

#### `get_coords_plan()`

- **功能：** 从基于基准的坐标系获取机械臂规划坐标
- **返回值：** 坐标浮点列表：[x, y, z, rx, ry, rz]

#### `send_coord(id, coord, speed)`

- **功能：** 向机械臂发送一个坐标
- **参数：**
  - `id`：向机械臂发送一个坐标，1-6 对应 [x, y, z, rx, ry, rz]
  - `coord`：坐标值（`float`）
      | 坐标 ID | 范围 |
      | ---- | ---- |
      | x | -293 ~ 293 |
      | y | -293 ~ 293 |
      | z | -128 ~ 434 |
      | rx | -180 ~ 180 |
      | ry | -180 ~ 180 |
      | rz | -180 ~ 180 |
  - `speed`：（`int`）1-100
- **Return value:** 
  - `1`: 完成

#### `send_coords(coords, speed, mode)`

- **功能：**：发送整体坐标和姿态，将机械臂头部从原点移动到您指定的点
- **参数：**
  - coords：：坐标列表，值`[x,y,z,rx,ry,rz]`，长度6
  - speed `(int)`：1 ~ 100
  - mode：`(int)` 0 - 非线性，1 - 直线运动
- **Return value:** 
  - `1`: 完成

#### `wait(t)`

- **功能：** 让当前 Python 线程等待指定时间。此方法不会暂停机械臂运动，也不会检查是否到位。
- **参数：** `t`（`int` 或 `float`）为等待秒数，须大于或等于 0。
- **返回值：** 当前机械臂实例（`self`），可用于链式调用。

#### `pause()`

- **功能:** 控制指令暂停核心并停止所有运动指令
- **返回值**:
  - `1` - 已停止
  - `0` - 没有停止
  - `-1` - 错误

#### `sync_send_angles(angles, speed, timeout=15)`

- **功能：** 同步状态下发送角度，到达目标点后返回
- **参数：**
  - `angles`：角度值列表（`List[float]`），长度 6
  - `speed`：（`int`）1 ~ 100
  - `timeout`: 默认15秒
- **返回值：**
  - `1`：完成

#### `sync_send_coords(coords, speed, mode=0, timeout=15)`

- **功能：** 同步状态下发送坐标，到达目标点后返回
- **参数：**
  - `coords`：坐标值列表（`List[float]`），长度6
  - `speed`：（`int`）1~100
  - `mode`：（`int`）0-非线性（默认），1-直线运动
  - `timeout`: 默认15秒
- **返回值：**
  - `1`：完成

#### `get_angles_coords()`

- **功能：**获取关节角度和坐标

- **返回值：**一个长度为12的列表，前六位为角度信息，后六位为坐标信息。

#### `is_paused()`

- **功能:** 检查程序是否暂停移动命令
- **返回值:**
  - `1` - 已暂停
  - `0` - 没有暂停
  - `-1` - 错误

#### `resume()`

- **功能:** 恢复机器人运动并完成上一个命令
- **返回值:**
  - `1` - 完成

#### `stop()`

- **功能:** 停止机器人运动
- **返回值**:
  - `1` - 已停止
  - `0` - 没有停止
  - `-1` - 错误

#### `is_in_position(data, flag)`

- **功能** : 判断是否在某个位置。
- **参数：**
  - `data`：提供一组数据，可以是角度，也可以是坐标值，如果输入角度长度范围是6，如果输入坐标值长度范围是6
  - `flag`（值范围0或1）
    - `0`: 角度
    - `1`: 坐标
- **返回值**:
  - `1` - 到达
  - `0` - 未到达
  - `-1` - 错误

#### `is_moving()`

- **功能:** 判断机器人是否运动
- **返回值:**
  - `1` 运动中
  - `0` 未运动
  - `-1` 错误

#### `angles_to_coords(angles)`

- **功能** : 将角度转为坐标。
- **参数：**
  - `angles`：`list` 所有角度的浮点列表。
- **返回值**: `list` 所有坐标的浮点列表。

#### `solve_inv_kinematics(target_coords, current_angles)`

- **功能** : 将坐标转为角度。
- **参数：**
  - `target_coords`: `list` 所有坐标的浮点列表。
  - `current_angles`: `list` 所有角度的浮点列表，机械臂当前角度
- **返回值**: `list` 所有角度的浮点列表。

#### `drag_start_record()`

- **功能** : 开始轨迹录制。
- **返回值**: `int` 录制队列长度。

#### `drag_end_record()`

- **功能** : 结束轨迹录制。
- **返回值**: `int` 录制队列长度。

#### `drag_get_record_data()`

- **功能** : 获取录制轨迹。此接口可匹配`drag_get_record_len`接口使用，如果队列长度为0，则返回-1.
- **返回值**: `list` 各关节的电位值（编码器值）和动作速度列表。eg: `[[J1_encoder,J2_encoder,J3_encoder,J4_encoder, J5_encoder, J6_encoder],[J1_run_speed, J2_run_speed, J3_run_speed, J4_run_speed, J5_run_speed, J6_run_speed]]`

#### `drag_get_record_len()`

- **功能** : 获取录制总点位数。
- **返回值**: `int` 录制队列长度。

#### `drag_clear_record_data()`

- **功能** : 清除录制轨迹。
- **返回值**: `int` 录制队列长度。

### 4. JOG运行与操作

#### `jog_angle(joint_id, direction, speed)`

- **功能：** 点动控制角度
- **参数**：
  - `joint_id`：表示机械臂的关节，用关节ID表示，范围是1~6
  - `direction(int)`：控制机械臂运动的方向，输入`0`为负值运动，输入`1`为正值运动
  - `speed`：1~100
- **返回值：**
- `1`：完成

#### `jog_coord(coord_id, direction, speed)`

- **功能：** 点动控制坐标
- **参数：**
  - `coord_id`: (`int`) 机械臂坐标范围：1~6
  - `direction`: (`int`) 控制机臂运动方向，`0` - 负值运动，`1` - 正值运动
  - `speed`: 1 ~ 100
- **返回值：**
- `1`: 完成

#### `jog_rpy(end_direction, direction, speed)`

- **功能：** 使末端绕基坐标系中固定轴旋转
- **参数：**
  - `end_direction`: (`int`) Roll、Pitch、Yaw（1-3）
  - `direction`: (`int`) 控制机臂运动方向，`1` - 正转，`0` - 反转
  - `speed`: (`int`) 1 ~ 100
- **返回值：**
- `1`: 完成

#### `jog_increment_angle(joint_id, increment, speed)`

- **功能**：关节步进，单关节角度增量控制
- **参数**：
  - `joint_id`：1-6
  - `increment`：基于当前位置角度的增量移动
  - `speed`：1~100
- **返回值**：
- `1`：完成

#### `jog_increment_coord(id, increment, speed)`

- **功能**：坐标步进，单坐标增量控制
- **参数**：
  - `id`：坐标 id 1-6
  - `increment`：基于当前位置坐标的增量移动
  - `speed`：1~100
- **返回值**：
- `1`：完成

#### `set_encoder(joint_id,coder,speed)`

- **功能**：设置单关节旋转为指定的潜在值

- **参数**
  - `joint_id`：(`int`) 1-6
  - `encoder`：0~4096
  - `speed`：1~100
- **返回值**：
- `1`：完成

#### `get_encoder(joint_id)`

- **功能**: 将单关节旋转设置为指定的电位值

- **参数**

  - `joint_id`: (`int`) 1-6 or 7 - gripper

- **返回值:** (`int`) 关节电位值

#### `set_encoders(encoders, speed)`

- **功能**: 设置机械手六个关节同步执行到指定位置。

- **参数**

  - `joint_id`: (`int`) 1-6
  - `encoder`: 0 ~ 4096
  - `speed`: 1 ~ 100
- **返回值:**
  - `1`: 完成

#### `get_encoders()`

- **功能**：获取机械臂的六个关节电位值。

- **返回值**：（`list`）电位值列表

### 5. 运行状态及设置

#### `get_joint_min_angle(joint_id)`

- **功能:** 获取指定关节的最小运动角度
- **参数:**
  - ` joint_id` : 输入关节ID（范围1-6）
- **返回值**：`float` 角度值

#### `get_joint_max_angle(joint_id)`

- **功能:** 获取指定关节的最大运动角度
- **参数:**
  - ` joint_id` : 输入关节ID（范围1-6）
- **返回值**：`float` 角度值

#### `set_joint_min(id, angle)`

- **功能:** 设置最小关节角度限制
- **参数:**
  - `id` : 输入关节ID（范围1-6）
  - `angle`: 参考[send_angle()](#send_angleid-degree-speed)接口中对应关节的限制信息，不得小于最小值
- **返回值:**
  - `1`: 完成

#### `set_joint_max(id, angle)`

- **功能：** 设置最大关节角度限制
- **参数：**
  - `id` ：输入关节ID（范围1-6）
  - `angle`：参考[send_angle()](#send_angleid-degree-speed)接口中对应关节的限制信息，不得大于最大值
- **返回值：**
  - `1`：完成
  
### 6. 关节电机控制

#### `is_servo_enable(servo_id)`

- **功能:** 检测关节连接状态
- **参数:** `servo id` 1-6
- **返回值:**
  - `1`: 连接成功
  - `0`: 未连接
  - `-1`: 错误

#### `is_all_servo_enable()`

- **功能:** 检测所有关节连接状态
- **返回值:**
  - `1`: 连接成功
  - `0`: 未连接
  - `-1`: 错误

#### `set_servo_calibration(servo_id)`

- **功能:** 校准指定关节，设置当前位置为角度零点，对应电位值为2048
- **参数**:
  - `servo_id`: 1 - 6
- **返回值:**
  - `1`: 完成

#### `release_servo(servo_id)`

- **功能:** 放松指定的单个舵机
- **参数**:
  - `servo_id`: 1 ~ 6
- **返回值:**
  - `1`: 放松成功
  - `0`: 放松失败
  - `-1`: 错误

#### `focus_servo(servo_id)`

- **功能**:上电指定舵机
- **参数**: `servo_id`: 1 ~ 6
- **返回值:**
  - `1`: 上电成功
  - `0`: 上电失败
  - `-1`: 错误

#### `set_servo_data(servo_id, data_id,  value, mode=None）`

- **功能:** 设置舵机指定地址的数据参数
- **参数**：
  - `servo_id`: (`int`) 关节 id 1 - 6
  - `data_id`: (`int`) 数据地址
  - `value`: (`int`) 0 - 4096
  - `mode`: 0 - 表示值为一个字节（默认），1 - 1 表示值为两个字节。
- **返回值:** 
  - `1`: 完成

#### `get_servo_data(servo_id, data_id, mode=None）`

- **功能：** 读取舵机指定地址的数据参数。
- **参数**：
  - `servo_id`: (`int`) 关节id 1 - 6
  - `data_id`: (`int`) 数据地址
  - `mode`: 0 - 表示值为一个字节（默认），1 - 1 表示值为两个字节。
- **返回值：** 0 ~ 4096

#### `joint_brake(joint_id）`

- **功能：** 使关节在运动时停止，缓冲距离与现有速度正相关
- **参数**：
- `joint_id`: (`int`) 关节id 1 - 6

- **返回值：**
- `1`: 完成

### 7. 9g 舵机

#### `move_round()`

- **功能**：驱动9g舵机顺时针旋转一圈
- **返回值**：
  - `1`: 完成

#### `set_four_pieces_zero()`

- **功能**：设置四子棋套装电机零位
- **返回值**：
  - `1`: 成功
  - `0`: 失败

### 8. 伺服状态值

#### `get_servo_speeds()`

- **功能**：获取所有关节的运动速度
- **返回值**： 一个列表

#### `get_servo_voltages()`

- **功能**：获取关节电压
- **返回值**： 一个列表， 电压值小于24 V

#### `get_servo_status()`

- **功能**：获取所有关节的运动状态
- **返回值**： 列表，[电压，传感器，温度，电流，角度，过载]，值为`0`表示无错误，值为`1`表示有错误

#### `get_servo_temps()`

- **功能**：获取关节温度
- **返回值**： 一个列表，单位摄氏度

#### `backup_servo_params(servo_id)`

- **功能**: 备份舵机参数，固件版本需大于7.4.0。（确认使用已有参数）
- **参数**:

  - `servo_id (int)`: 舵机ID，范围 1 ~ 6; 254 - all servos

- **返回值**：
  - `1`: 完成

#### `restore_servo_params(servo_id)`

- **功能**: 恢复舵机参数，固件版本需大于7.4.0。（有进行参数备份的情况下使用有效）
- **参数**:

  - `servo_id (int)`: 舵机ID，范围 1 ~ 6; 254 - all servos

- **返回值**：
  - `1`: 完成

### 9. 机械臂末端IO控制

#### `set_color(r, g, b)`

- **功能**: 设置机械臂末端灯光颜色
- **参数**:

  - `r (int)`: 0 ~ 255

  - `g (int)`: 0 ~ 255

  - `b (int)`: 0 ~ 255
- **返回值**：
  - `1`: 完成
  
#### `set_digital_output(pin_no, pin_signal)`

- **功能:** 设置IO状态
- **参数**
  - `pin_no` (int): 引脚号，23 / 33
  - `pin_signal` (int): 0 / 1
- **返回值**：
  - `1`: 完成

#### `get_digital_input(pin_no)`

- **功能:** 获取IO状态
- **参数**: `pin_no` (int), 19 / 22
- **返回值**: 0 或 1

#### `set_pin_mode(pin_no, pin_mode)`

- **功能:** 设置原子中指定引脚的状态模式。
- **参数**
  - `pin_no` (int): 末端引脚号
  - `pin_mode` (int): 0 - 运行状态, 1 - 停止状态, 2 - 上拉模式
  - `1`: 完成

### 10. 机械臂末端夹爪控制

#### `set_gripper_state(flag, speed, _type_1=None)`

- **功能**: 让夹爪以指定的速度进入到指定的状态

- **参数**:

  - `flag (int) `: 0 - 打开 1 - 关闭, 254 - 释放

  - `speed (int)`: 0 ~ 100

  - `_type_1 (int)`:

    - `1` : 自适应夹爪 (默认是自适应夹爪)

    - `2` : 五指灵巧手

    - `3` : 平行夹爪

    - `4` : 柔性夹爪
- **返回值**：
  - `1`: 完成

#### `set_gripper_value(gripper_value, speed, gripper_type=None, is_torque=None)`

- **功能**: 让夹爪以指定的速度转动到指定的位置

- **参数**:

  - `gripper_value (int) `: 0 ~ 100

  - `speed (int)`: 0 ~ 100

  - `gripper_type (int)`:

    - `1` : 自适应夹爪 (默认是自适应夹爪)

    - `2` : 五指灵巧手

    - `3` : 平行夹爪

    - `4` : 柔性夹爪
  - `is_torque (int)`：夹爪是否是力控类型，如果没有类型参数，则可以省略此参数。（**注意：仅当末端 Atom 固件版本 ≥ 6.5 时才支持该参数**）
    - `0`: 非力控夹爪
    - `1`：力控夹爪
- **返回值**：
  - `1`: 完成

#### `gripper_stop()`

- **功能**: 停止夹爪运动
- **返回值**：
  - `1`: 完成

#### `set_gripper_calibration()`

- **功能**: 将夹爪的当前位置设置为零位
- **返回值**：
  - `1`: 完成

#### `is_gripper_moving()`

- **功能**: 判断夹爪是否正在运行
- **返回值**：
  - `0`: 没有运行
  - `1`: 正在运行
  - `-1`: 错误

#### `get_gripper_value(gripper_type=1)`

- **功能**: 获取夹爪的当前位置数据信息
- **参数**:
  - `gripper_type`: (int) 默认 1
    - 1:  自适应夹爪
    - 3: 平行夹爪
    - 4: 柔性夹爪
- **返回值**：夹爪的数据信息 (int)
  
#### `set_pwm_output(channel, frequency, pin_val)`

- **功能**: PWM 控制
- **参数**:
- `channel` : (int): IO 编号。
- `frequency`: (int): 时钟频率
- `pin_val`: (int) 占空比 0 ~ 256；128 表示 50%
- **返回值**：
  - `1`: 完成

#### `is_torque_gripper()`

- **功能：** 读取夹爪固件版本，判断是否为力控夹爪。
- **返回值：**
  - `1`：力控夹爪（主版本号为 3，次版本号 ≥ 40）。
  - `0`：非力控夹爪（主版本号为 3，次版本号为 0 ~ 10）。
  - `-1`：无法识别夹爪类型或读取版本失败。

#### `set_HTS_gripper_torque(torque)`

- **功能**: 设置自适应夹爪力矩
- **参数**: 
  - `torque`: (int): 150 ~ 980
- **返回值**:
  - `0`: 设置失败
  - `1`: 设置成功

#### `get_HTS_gripper_torque()`

- **功能**: 获取自适应夹爪力矩
- **返回值**:  (int) 150 ~ 980

#### `get_gripper_protect_current()`

- **功能**: 获取夹爪保护电流
- **返回值**:  (int) 1 ~ 500

#### `set_gripper_protect_current(current)`

- **功能**: 设置夹爪保护电流
- **参数**: 
  - `current`: (int): 1 ~ 500
- **返回值**:
  - `1`: 完成

#### `init_gripper()`

- **功能**: 初始化夹爪
- **返回值**: 
  - `1`: 完成

### 11. 设置底部IO输入/输出状态

串口 `MyCobot280` 和 `MyCobot280Socket` 的 A0～A3 接口，成功时返回 `[pin_no, value]`，无回复或回包校验失败时返回 `-1`。`unoq_bridge=True` 的 UNO Q Bridge 路径暂未同步，仍使用旧返回值。

**UNO R4 WiFi** 使用以下四个接口时，`pin_no` 均为整数 2～19，全部可输入或输出。14～19 对应顶部功能接口组五的 A0～A5，按数字电平使用。0、1 保留给 Atom 串口。上电时 2、5 默认输出高电平，其他可用脚的模式为 `0xFF`（255）。先用 `set_basic_io_mode(pin_no, 0)` 设为输入再读，或用 `set_basic_io_mode(pin_no, 1)` 设为输出再写。模式不匹配时固件不回复，接口返回 `-1`。启用 `uno_r4=True` 后，超出 2～19 的引脚、非法模式或电平会在发送前抛出 `MyCobot280DataException`。

以下各接口的引脚列表及上电状态表适用于 **280 M5**。

280 M5 的引脚 `1`、`3` 仅在使用 WiFi 或蓝牙通信时可用作 GPIO。使用时请勿连接 Type-C 线。两脚上电时未设置 GPIO 模式，无默认电平。退出 WiFi 或蓝牙通信后恢复 Type-C 串口功能。

#### `set_basic_output(pin_no, pin_signal)`

- **功能**：设置底部引脚号的输出电平。该脚需要先处于输出模式。
- **参数**：
  - `pin_no` (`int`)：`1、2、3、5、19、21、22、26`。`35、36` 不能作为输出。
  - `pin_signal` (`int`): 0 - 低电平，1 - 高电平。
- **返回值:**
  - 成功：`[pin_no, pin_signal]`
  - 失败：`-1`

#### `get_basic_input(pin_no)`

- **功能:** 获取底部引脚号的输入电平。该脚需要先处于输入模式。
- **参数:**
  - `pin_no` (`int`)：`1、2、3、5、19、21、22、26、35、36`
- **返回值:**
  - 成功：`[pin_no, pin_signal]`，其中 `pin_signal` 为 `0` 低电平、`1` 高电平
  - 失败：`-1`

#### `set_basic_io_mode(pin_no, pin_mode)`

- **功能:** 设置底部引脚的输入/输出模式。
- **参数:**
  - `pin_no` (`int`)：`pin_mode=0` 时可用 `1、2、3、5、19、21、22、26、35、36`；`pin_mode=1` 时可用 `1、2、3、5、19、21、22、26`
  - `pin_mode` (`int`): `0` 输入，`1` 输出。`35、36` 只能设为输入。
- **返回值:**
  - 成功：`[pin_no, pin_mode]`
  - 失败：`-1`

#### `get_basic_io_mode(pin_no)`

- **功能:** 读取底部引脚的输入/输出模式。
- **参数:**
  - `pin_no` (`int`)：`1、2、3、5、19、21、22、26、35、36`
- **返回值:**
  - 成功：`[pin_no, pin_mode]`
  - 失败：`-1`

| `pin_mode` | 含义 | 上电时处于该模式的引脚 |
| --- | --- | --- |
| `0` | 输入 | `35`、`36` |
| `1` | 输出 | `2`、`5` |
| `0xFF`（`255`） | 上电后尚未设置 GPIO 模式 | `1`、`3`、`19`、`21`、`22`、`26` |

### 12. 底座通用 I2C

以下接口仅适用于 280 M5，串口 `MyCobot280` 和 `MyCobot280Socket` 可用。SDA=`GPIO21`，SCL=`GPIO22`。上电默认仍是 TOF；调用 `C4`、`C0` 或 21/22 的 GPIO 命令会占用这对脚。该接口主机等待 `300 ms`，超时不重发。

#### `get_i2c_data(addr, reg, data_len)`

- **功能:** 从底座 I2C 设备读取数据。
- **参数:**
  - `addr` (`int`)：7 位地址，`0x00 ~ 0x7D`
  - `reg` (`int`)：寄存器地址。`0xFFFF` 表示不写寄存器；`reg <= 0xFF` 按 8 位寄存器，否则按 16 位寄存器
  - `data_len` (`int`)：读取长度为 `1 ~ 32` 字节（`0x01 ~ 0x20`）
- **返回值:**
  - 成功：`list`，例如 `[0x12, 0x34]`
  - 失败：`1` 无从机应答，`2` 超时，`3` 参数非法
  - 无回包或回包无效：`-1`

#### `set_i2c_data(addr, reg, data)`

- **功能:** 向底座 I2C 设备写入数据。
- **参数:**
  - `addr` (`int`)：7 位地址，`0x00 ~ 0x7D`
  - `reg` (`int`)：寄存器地址。`0xFFFF` 表示不写寄存器
  - `data` (`list`)：写入字节列表，长度为 `1 ~ 32` 字节（`0x01 ~ 0x20`），每个元素为 `0 ~ 255`
- **返回值:**
  - 成功：`1`
  - 设备返回错误：`[0, 1]` 无从机应答，`[0, 2]` 超时，`[0, 3]` 参数非法
  - 无回包或回包无效：`-1`

#### 已验证的底座 I2C 模块

下面记录已用 `get_i2c_data()` / `set_i2c_data()` 实机验证过的模块读法。`get_i2c_data()` 读取成功时返回原始字节，单位换算在应用层完成。

- Ultrasonic-I2C
- Joystick2，含坐标、按键和 RGB 灯
- ToF Ranging Unit（VL53L0X）
- RFID2
- ENV-IV（SHT40 + BMP280）
- 1-to-3 HUB

使用注意：

- 主机每次 I2C 等待 `300 ms`，超时不重发。这只覆盖总线应答。超声波测距、SHT40 转换、BMP280 强制测量等传感器自己的时间，要在应用层另等。
- 用 `write_ret == 1` 判断 `set_i2c_data()` 是否写入成功。设备返回错误时，列表 `[0, 错误码]` 的第一个字节表示写入失败。
- `reg=0xFFFF` 表示这次传输不带寄存器地址。
- 调用通用 I2C 后会占用 `GPIO21` / `GPIO22`。测完后可用 `get_tof_distance()` 把总线还给板载 TOF。
- 一次只让一个流程占用总线。示例里的串口请换成实际端口。Socket 用法相同，只需改成 `MyCobot280Socket` 实例。
- 下面示例默认已经创建 `mc`。处理读取结果前，请先确认 `get_i2c_data()` 返回的是 `list`。

```python
from pymycobot import MyCobot280
import time

mc = MyCobot280("COM3")
```

| 模块 | 地址 | 读法要点 | 应用层换算 |
|---|---|---|---|
| Ultrasonic-I2C | `0x57` | 写 `[0x01]`，等 `100~120 ms`，再读 3 字节 | 24 bit 微米值 `/ 1000` 得 mm |
| Joystick2 | `0x63` | 读 `0x00` 共 4 字节，读 `0x20` 共 1 字节；RGB 写 `0x30` | X/Y 小端；按键 `0` 按下；灯为 `BB GG RR` |
| ToF Ranging Unit | `0x29` | 先初始化 VL53L0X，再单次测距 | `status == 11` 时距离单位 mm |
| RFID2 | `0x28` | 初始化后寻卡、防冲突，再读 FIFO | 前 4 字节为 UID，第 5 字节为 BCC |
| ENV-IV SHT40 | `0x44` | 写 `0xFD`，等约 `10 ms`，再读 6 字节 | 温度 °C，湿度 %RH |
| ENV-IV BMP280 | `0x76` | 读 ID 和校准系数，强制测量后读数 | 气压 hPa；也会给出一路温度 |
| 1-to-3 HUB | 无 | 三路并联，没有自己的地址 | 仍按各传感器原地址访问 |

地址相同的设备不能同时挂在 HUB 或同一条底座 I2C 上。例如 ToF Ranging Unit 是 `0x29`，板载 TOF 也可能是 `0x29`。

##### Ultrasonic-I2C

地址 `0x57`，无寄存器访问。写 `[0x01]` 启动一次测距，必须等待 `100~120 ms`。立刻读会失败，常见返回 `1`。读回 3 字节后，按 24 bit 微米值换算毫米。

```python
write_ret = mc.set_i2c_data(0x57, 0xFFFF, [0x01])
if write_ret != 1:
    print("失败", write_ret)
else:
    time.sleep(0.12)
    data = mc.get_i2c_data(0x57, 0xFFFF, 3)
    if isinstance(data, list) and len(data) == 3:
        distance_mm = ((data[0] << 16) | (data[1] << 8) | data[2]) / 1000
        print(distance_mm)
    else:
        print("失败", data)
```

##### Joystick2

地址 `0x63`。

- 寄存器 `0x00` 读 4 字节：X、Y 各 16 bit，小端，范围 `0~65535`。
- 寄存器 `0x20` 读 1 字节：`0` 按下，`1` 松开。
- 寄存器 `0x30` 写 RGB。写 3 字节，顺序 `BB GG RR`。红 `[0, 0, 255]`，绿 `[0, 255, 0]`，蓝 `[255, 0, 0]`。

```python
xy = mc.get_i2c_data(0x63, 0x00, 4)
btn = mc.get_i2c_data(0x63, 0x20, 1)
if isinstance(xy, list) and len(xy) == 4:
    x = xy[0] | (xy[1] << 8)
    y = xy[2] | (xy[3] << 8)
    print(x, y)
else:
    print("失败", xy)
if isinstance(btn, list) and len(btn) == 1:
    print("pressed" if btn[0] == 0 else "released")
else:
    print("失败", btn)

rgb_bgr = [0x00, 0x00, 0xFF]  # 红，BB GG RR
write_ret = mc.set_i2c_data(0x63, 0x30, rgb_bgr)
rgb_read = mc.get_i2c_data(0x63, 0x30, 3)
if write_ret == 1 and rgb_read == rgb_bgr:
    print(rgb_read)
else:
    print("失败", write_ret, rgb_read)
```

灯的观感颜色可能和名称不完全一样；全 `0` 不一定看起来像熄灭。文档按协议记录写入值，不以观感颜色作为判定条件。写完后应再读回 3 字节，确认与写入一致。

##### ToF Ranging Unit

芯片 VL53L0X，地址 `0x29`。上电后不能直接读出有效距离，必须先初始化。芯片 ID 寄存器 `0xC0` 期望 `[238]`，即 `0xEE`。量程大约 `3~200 cm`。

结果寄存器 `0x14` 读 12 字节：

- `status = (raw[0] & 0x78) >> 3`
- `distance_mm = (raw[10] << 8) | raw[11]`
- `status == 11` 表示测距完成且有效
- `status == 9`，或距离 `8190` / `8191`，表示本次测距无效。这不是 I2C 失败。视野里没有有效目标时常见这种情况。

下面是实机通过的初始化和单次测距流程。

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
    print("失败", status, distance_mm)
```

##### RFID2

芯片 WS1850S，地址 `0x28`。寄存器读写兼容 MFRC522。版本寄存器 `0x37` 期望 `[21]`，即 `0x15`。不要用旧 RC522 的 `0x91` / `0x92` 判断在线。

读卡流程：软复位并初始化，先发 WUPA `0x52`，失败再发 REQA `0x26`，然后防冲突 `0x93 0x20`，最后从 FIFO `0x09` 读 5 字节。前 4 字节是 UID，第 5 字节是 BCC。卡需要贴到大约 `20 mm` 以内。

没卡时，寻卡会因定时器超时失败。版本寄存器仍能读到 `[21]`。这表示模块在线，只是这次没有卡。FIFO 连续读写都停在寄存器 `0x09`。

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
    print("失败", version)
else:
    rfid_init()
    wupa_ok, _ = rfid_transceive([0x52], 7)
    if not wupa_ok:
        reqa_ok, _ = rfid_transceive([0x26], 7)
        if not reqa_ok:
            print("没有卡")
            raise SystemExit(0)

    anticoll_ok, _ = rfid_transceive([0x93, 0x20], 0)
    if not anticoll_ok:
        print("防冲突失败")
        raise SystemExit(0)

    uid = mc.get_i2c_data(RFID_ADDR, 0x09, 5)
    if isinstance(uid, list) and len(uid) == 5:
        bcc_ok = uid[4] == (uid[0] ^ uid[1] ^ uid[2] ^ uid[3])
        print("".join("{:02X}".format(byte) for byte in uid[:4]), "OK" if bcc_ok else "BCC错")
    else:
        print("失败", uid)
```

##### ENV-IV

ENV-IV 测温度、湿度和气压。

- SHT40，地址 `0x44`：温度、湿度
- BMP280，地址 `0x76`：气压，也会给出一路温度

最终温度和湿度取 SHT40，气压取 BMP280。两路温度可能相差零点几度，这是两颗芯片各自的读数。

SHT40 没有寄存器地址。必须先写 `0xFD`，等约 `10 ms`，再读 6 字节。直接空读会超时。6 字节依次为温度高字节、温度低字节、温度 CRC、湿度高字节、湿度低字节、湿度 CRC。CRC 初值 `0xFF`，多项式 `0x31`。

BMP280 芯片 ID 寄存器 `0xD0` 期望 `[88]`，即 `0x58`。先读 `0x88` 起的 12 组校准系数，再写强制测量 `0xF4=0xB6`，等约 `100 ms` 后读温度和气压原始值。在这套主机轮询里，不用正常模式 `0xB7` 去等 measuring 位清零。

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
        print("失败", write_ret)
        return None
    time.sleep(0.01)
    raw = mc.get_i2c_data(SHT40_ADDR, 0xFFFF, 6)
    if not isinstance(raw, list) or len(raw) != 6:
        print("失败", raw)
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
        print("失败", "SHT40 CRC 错")
        return None
    return temp_c, humidity

def read_bmp280():
    chip_id = mc.get_i2c_data(BMP280_ADDR, 0xD0, 1)
    if not isinstance(chip_id, list) or chip_id != [0x58]:
        print("失败", chip_id)
        return None

    calib = []
    for index in range(12):
        pair = mc.get_i2c_data(BMP280_ADDR, 0x88 + index * 2, 2)
        if not isinstance(pair, list) or len(pair) != 2:
            print("失败", pair)
            return None
        value = pair[0] | (pair[1] << 8)
        if index != 0 and index != 3 and value >= 0x8000:
            value -= 0x10000
        calib.append(value)

    if mc.set_i2c_data(BMP280_ADDR, 0xF5, [0x00]) != 1 or mc.set_i2c_data(BMP280_ADDR, 0xF4, [0xB6]) != 1:
        print("失败", "BMP280 配置失败")
        return None
    time.sleep(0.1)

    temp_raw = mc.get_i2c_data(BMP280_ADDR, 0xFA, 3)
    press_raw = mc.get_i2c_data(BMP280_ADDR, 0xF7, 3)
    if not isinstance(temp_raw, list) or len(temp_raw) != 3 or not isinstance(press_raw, list) or len(press_raw) != 3:
        print("失败", temp_raw, press_raw)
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
    print("温度 {:.2f} °C".format(temperature_c))
    print("湿度 {:.2f} %RH".format(humidity))
    print("气压 {:.2f} hPa".format(pressure_hpa))
else:
    print("失败", "ENV-IV 读取不完整")
```

##### 1-to-3 HUB

HUB 是无源拓展坞，把底座 4-pin 口扩成 3 路。它没有芯片，也没有 I2C 地址，读不到“HUB 数据”。三路在电路上直接并联，插上的传感器仍按原地址访问。

已验证组合：HUB 上同时接 RFID2 和 ENV-IV。可同时读到 RFID2 版本 `[21]`，以及 ENV-IV 的温度、湿度、气压。能一起挂上的模块必须地址不同，例如 Joystick2 `0x63`、Ultrasonic `0x57`、RFID2 `0x28`、ENV-IV 的 `0x44` 和 `0x76`。

```python
RFID_ADDR = 0x28
SHT40_ADDR = 0x44
BMP280_ADDR = 0x76

rfid_version = mc.get_i2c_data(RFID_ADDR, 0x37, 1)
if not isinstance(rfid_version, list) or rfid_version != [0x15]:
    print("失败", rfid_version)
else:
    print("RFID2", rfid_version)

write_ret = mc.set_i2c_data(SHT40_ADDR, 0xFFFF, [0xFD])
if write_ret != 1:
    print("失败", write_ret)
else:
    time.sleep(0.01)
    sht40_raw = mc.get_i2c_data(SHT40_ADDR, 0xFFFF, 6)
    if isinstance(sht40_raw, list) and len(sht40_raw) == 6:
        print("SHT40", sht40_raw)
    else:
        print("失败", sht40_raw)

bmp_id = mc.get_i2c_data(BMP280_ADDR, 0xD0, 1)
if isinstance(bmp_id, list) and bmp_id == [0x58]:
    print("BMP280", bmp_id)
else:
    print("失败", bmp_id)
```

完整温湿度、气压换算仍按上面的 ENV-IV 示例。HUB 只负责把多路接到同一条总线上。

##### 实测时需要区分的失败

| 现象 | 含义 |
|---|---|
| 读返回 `1` / `2` / `3` / `-1` | 总线无从机、超时、参数非法或无回包 |
| 超声波启动后立刻读失败 | 没等够 `100~120 ms` |
| ToF `status != 11`，距离 `8190` / `8191` | 本次测距无效，模块仍在线 |
| RFID 版本能读到，寻卡失败 | 模块在线，当前没有卡或卡距太远 |
| SHT40 直接空读超时 | 还没写测量命令 `0xFD` |
| 写接口返回 `[0, 1]` | 从机未应答，请检查设备地址、供电和接线 |

### 13. WLAN 设置

**UNO R4 WiFi** 建议通过 USB 配网。账号和密码按 UTF-8 编码后分别最多 32、64 字节。`set_ssid_pwd()` 保存后自动重连，`get_ssid_pwd()` 返回 `(account, password)`，请勿将密码写入日志。`set_server_port()` 接受 1～32767，修改后 TCP 服务重启，请用新端口重新连接。网络配置和端口掉电保存。设置成功返回 `1`，无回复或回包无效返回 `-1`。参数超限抛出 `MyCobot280DataException`。

#### `set_ssid_pwd(account, password)`

- **功能:** 更改连接的wifi. （适用于 M5 和 UNO R4 WiFi）
- **参数:**
  - `account` (`str`) 新的 wifi 账户
  - `password` (`str`) 新的 wifi 密码
- **返回值:**
   - `1`: 完成

#### `get_ssid_pwd()`

- **功能:** 获取连接的wifi账号和密码. （适用于 M5 和 UNO R4 WiFi）
- **返回值:** 当前连接的wifi账号和密码

#### `get_wifi_ip_port()`

- **功能**：读取当前 WiFi IPv4 地址和已保存的 TCP 端口（`0xB3` 指令）。仅适用于 UNO R4 WiFi V1.0.1 及以上固件。首次连接建议通过 USB 串口查询，已连接的 Socket 客户端也可调用。
- **返回值**：
  - `(ip, port)`：IP 为 `str`，端口为 `int`，例如 `('192.168.1.23', 9000)`。
  - 未连接 WiFi 或尚未分配 IP 时返回 `('0.0.0.0', port)`，端口仍为已保存的值。请等待分配 IP 后再连接。
  - 无回包或回包无效时返回 `-1`。

#### `set_server_port(port)`

- **功能:** 更改服务器的连接端口
- **参数:**
  - `port` (`int`) 服务器的新连接端口
- **返回值:**
   - `1`: 完成

### 14. TOF

#### `get_tof_distance()`

- **功能:** 获取检测到的距离(需要外部距离检测器)
- **返回值:** 检测到的距离值，单位为mm。

### 15. 通信模式

#### `set_transponder_mode(mode)`

- **功能:** 设置串口传输模式
- **参数:**
  - `mode` : 0 - 关闭透传，1 - 打开透传
- **返回值:**
   - `1`: 完成

#### `get_transponder_mode()`

- **功能:** 获得串口传输的配置信息
- **返回值:**
   - `1`: 打开透传，检测所有数据
   - `0`: 关闭透传

### 16. 坐标变换

#### `set_tool_reference(coords)`

- **功能:** 设置工具坐标系
- **参数**：
  - `coords`: (`list`) [x, y, z, rx, ry, rz].
    
  | Coord Id | range      |
  | ---- |------------|
  | x | -280 ~ 280 |
  | y | -280 ~ 280 |
  | z | -280 ~ 280 |
  | rx | -180 ~ 180 |
  | ry | -180 ~ 180 |
  | rz | -180 ~ 180 |

- **返回值:** 
  - `1`: 完成

#### `get_tool_reference(coords)`

- **功能:** 获取工具坐标系
- **返回值:** (`list`) [x, y, z, rx, ry, rz]

#### `set_world_reference(coords)`

- **功能:** 设置世界坐标系
- **参数**：
  - `coords`: (`list`) [x, y, z, rx, ry, rz].

  | Coord Id | range        |
  | ---- |--------------|
  | x | -280 ~ 280   |
  | y | -280 ~ 280   |
  | z | -280 ~ 280   |
  | rx | -3.14 ~ 3.14 |
  | ry | -3.14 ~ 3.14 |
  | rz | -3.14 ~ 3.14 |

- **返回值:** 
  - `1`: 完成

#### `get_world_reference()`

- **功能:** 获取世界坐标系.
- **返回值:** `list` [x, y, z, rx, ry, rz].

#### `set_reference_frame(rftype)`

- **功能:** 设置基坐标系
- **参数：**
  - `rftype`: 0 - 基坐标（默认） 1 - 世界坐标.
- **返回值:**
   - `1`: 完成

#### `get_reference_frame()`

- **功能:** 获取基坐标系
- **返回值:** (`list`) [x, y, z, rx, ry, rz].

#### `set_movement_type(move_type)`

- **功能:** 设置移动类型
- **参数**：
  - `move_type`: 1 - movel, 0 - moveJ.
- **返回值:**
   - `1`: 完成

#### `get_movement_type()`

- **功能:** 获取移动类型
- **返回值:**
  - `1` - movel
  - `0` - moveJ

#### `set_end_type(end)`

- **功能:** 设置末端坐标系
- **参数:**
  - `end (int)`: `0` - 法兰（默认）, `1` - 工具
- **返回值:**
   - `1`: 完成

#### `get_end_type()`

- **功能:** 获取末端坐标系
- **返回值:**
  - `0` - 法兰（默认）
  - `1` - 工具


### 17. 树莓派 -- GPIO

#### `gpio_init()`

- **功能**: 初始化 GPIO 模块，设置 BCM 模式
- **返回值:**
   - `1`: 完成

#### `gpio_output(pin, v)`

- **功能**: 设置GPIO输出值

- **参数**

  - `pin` (`int`) 引脚编号
  - `v` (`int`):0 -设置为低电平 1 -设置为高电平
- **返回值:**
   - `1`: 完成

### 18. utils（模块）

该模块支持一些帮助方法，使用之前在文件开头输入代码导入模块：

```python
from pymycobot import utils
```

#### `utils.get_port_list()`

- **功能**: 获取当前所有串口号列表

- **返回值:** 串口列表(`list`)

#### `utils.detect_port_of_basic()`

- **功能**: 返回第一个检测到的 M5 Basic 的串口号。(只会返回一个串口号)

- **返回值:** 返回检测到的端口号，如果没有监测到串口号则返回：None

## MyCobot 280 Socket

> 注意：
> raspberryPi版本 仅支持python3
> 使用此类前提的机械臂有服务器，并且已经开启服务。

使用TCP/IP控制机械臂

### 客户端

```python
# 示例
from pymycobot import MyCobot280Socket
# 默认使用端口 9000
mc = MyCobot280Socket("192.168.10.10", 9000, timeout=1.0)

res = mc.get_angles()
print(res)

mc.send_angles([0,0,0,0,0,0],20)
...
```

### 服务端

服务端文件在`demo文件夹`中，具体请检查demo文件夹中的[Server_280.py](../demo/Server_280.py)文件

Arduino UNO Q 使用 Bridge RPC 版本服务端时，请使用 [Server_280_UNOQ.py](../demo/Server_280_UNOQ.py)。该服务端内部调用 `XferBridgeMsg`，不依赖 `/dev/mycobot` 串口设备。客户端仍然使用 `MyCobot280Socket(ip, 9000)`，必要时可通过 `timeout` 参数设置 socket 读取超时。

### socket 控制

> 注意：
> 大部分方法与 MyCobot280 类相同，这里只列出新方法。


#### `set_gpio_mode(mode)`

- **功能**: 设置树莓派GPIO针脚模式

- **参数**

  - `mode` (`str`) "BCM" 或者 "BOARD" 进入相应模式

#### `set_gpio_out(pin_no, mode)`

- **功能**: 设置引脚作为输入或者输出

- **参数**

  - `pin_no` (`int`) 引脚编号.
  - `mode` (`str`) `in` - 输入 ； `out` - 输出

#### `set_gpio_output(pin_no, state)`

- **功能**: 将引脚设置为高，低电平

- **参数**

  - `pin_no` (`int`) 引脚编号.
  - `state` (`int`) 0-设置为低电平 1-设置为高电平

#### `get_gpio_in(pin_no)`

- **功能**: 获取引脚电平状态

- **参数**

  - `pin_no` (`int`) 引脚编号
- **返回值:**  0 为低电平 1 为高电平
