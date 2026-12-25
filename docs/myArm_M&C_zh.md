# MyArm

[toc]
## API 使用说明

> API (Application Programming Interface), 也称为应用程序编程接口函数，是预定义的函数。使用以下函数接口时，请在开始时输入以下代码导入我们的 API 库，否则将无法成功运行

```python
# 示例
from pymycobot import MyArmM

mam = MyArmM('/dev/ttyAMA1')

# 获取所有关节的当前角度
angles = mam.get_joints_angle()
print(angles)

# 设置关节1移动到40, 速度为20
mam.set_joint_angle(1, 40, 20)
```

## MyArmAPI(M&C)

> 此接口由`MyArmM`和`MyArmC`共享
 
### 1. 机器人状态查询


#### `get_robot_modified_version()`

- **描述:** 获取机器人更正版本号

- **返回:** 主控固件修订号（`int`）。未收到有效数据时返回 `None`。

#### `get_robot_firmware_version()`

- **描述:** 获取机器人固件版本（主次版本）

- **返回:** 主控固件版本号（`float`），原始值除以 10。未收到有效数据时返回 `None`。

#### `get_robot_tool_modified_version()`

- **描述:** 获取机器人工具修正版本

- **返回:** 末端 Atom 固件修订号（`int`）。未收到有效数据时返回 `None`。

#### `get_robot_tool_firmware_version()`

- **描述:** 获取机器人工具固件版本(末端Atom)

- **返回:** 末端 Atom 固件版本号（`float`），原始值除以 10。未收到有效数据时返回 `None`。

#### `set_robot_err_check_state(status)`

- **描述:** 设置错误检测状态 您可以关闭错误检测，但除非必要，否则不要将其关闭

- **参数:**

  - **status (int): 1 打开; 0 关闭**

- **返回:** `None`。发送指令后不等待回包。

#### `get_robot_err_check_state()`

- **描述:** 读取错误检测状态

- **返回:** `1` 表示已开启错误检测，`0` 表示已关闭。未收到有效数据时返回 `None`。

#### `get_robot_error_status()`

- **描述:** 获取机器人错误状态。

- **返回:** 按关节排列的错误状态列表。每项为 `0`（无错误）或从 0 开始的错误位编号列表。例如，`[[1, 3], 0, 0, 0, 0, 0, 0, 0]` 表示第一项的第 1、3 位被置位。读取超时设为 90 秒。未收到有效数据时返回 `None`。

#### `get_robot_power_status()`

- **描述:** 获取机器人电源状态

- **返回:** `1` 表示已上电，`0` 表示已断电。未收到有效数据时返回 `None`。

#### `set_robot_power_on()`

- **描述:** 将机器人设置为开机状态

- **返回:** 设备回包中的应答值（`int`）。未收到有效数据时返回 `None`。

#### `set_robot_power_off()`

- **描述:** 将机器人设置为关机状态

- **返回:** 设备回包中的应答值（`int`）。未收到有效数据时返回 `None`。

#### `clear_robot_err()`

- **描述:** 清除机器人异常，忽略错误接头，继续移动

- **返回:** `None`。发送指令后不等待回包。

#### `set_recv_queue_max_len(max_len)`

- **描述:** 设置接收命令队列的总长度

- **返回:** `None`。发送指令后不等待回包。

#### `get_recv_queue_max_len()`

- **描述:** 读取命令队列的总长度，默认长度为 100

- **返回:** 接收队列可容纳的最大指令数（`int`）。未收到有效数据时返回 `None`。

#### `clear_recv_queue()`

- **描述:** 清除接收命令的队列

- **返回:** `None`。发送指令后不等待回包。

#### `get_recv_queue_len()`

- **描述:** 读取接收队列的当前长度

- **返回:** 接收队列中的当前指令数（`int`）。未收到有效数据时返回 `None`。

### 2. 关节伺服控制

#### `get_joint_angle(joint_id)`

- **描述:** 获取指定关节的当前角度

- **参数:**

  - **joint_id (int): 0 - 254**

- **返回:** 指定关节的当前角度（`float`），单位为度。未收到有效数据时返回 `None`。

#### `get_joints_angle()`

- **描述:** 获取所有关节的当前角度

- **返回:** 按关节顺序排列的当前角度列表（`list[float]`），单位为度。未收到有效数据时返回 `None`。

#### `get_joints_max()`

- **描述:** 读取所有关节的最大角度

- **返回:** 各关节的角度上限列表（`list[float]`），单位为度。未收到有效数据时返回 `None`。

#### `get_joints_min()`

- **描述:** 读取所有关节的最小角度

- **返回:** 各关节的角度下限列表（`list[float]`），单位为度。未收到有效数据时返回 `None`。

#### `get_joints_coord()`

- **描述:** 读取机械臂末端的当前位置和姿态。
- **返回:** 列表 `[x, y, z, rx, ry, rz]`。前三项为位置（毫米），后三项为姿态角（度）。未收到有效数据时返回 `None`。

### 3. 伺服电机控制

#### `set_servo_calibrate(servo_id)`

- **描述:** 设置指定伺服电机的零位

- **参数:**

  - **servo_id (int): 0 - 254**

- **返回:** `None`。发送指令后不等待回包。

#### `get_servo_encoder(servo_id)`

- **描述:** 获取指定伺服电机的当前编码器电位值

- **参数:**

  - **servo_id (int): 0 - 254**

- **返回:** 指定舵机的编码器值（`int`），范围为 0 至 4095。未收到有效数据时返回 `None`。

#### `get_servos_encoder()`

- **描述:** 获取多个伺服电机的当前编码器电位值

- **返回:** 各舵机的编码器值列表（`list[int]`）。未收到有效数据时返回 `None`。

#### `get_servos_speed()`

- **描述:** 获取多个伺服电机的当前运动速度

- **返回:** 各舵机的当前速度列表（`list[int]`）。未收到有效数据时返回 `None`。

#### `is_all_servos_enabled()`

- **描述:** 获取多个伺服电机的连接状态

- **返回:** 8 个舵机的连接状态列表（`list[int]`）。每项为 `1`（连接成功）或 `0`（连接失败）。未收到有效数据时返回 `None`。

#### `get_servos_temp()`

- **描述:** 获取多个伺服电机的温度

- **返回:** 各舵机的温度列表（`list[int]`）。未收到有效数据时返回 `None`。

#### `get_servos_voltage()`

- **描述:** 获取多个伺服电机的电压

- **返回:** 各舵机的电压列表（`list[float]`），每项为原始值除以 10。未收到有效数据时返回 `None`。

#### `get_servos_current()`

- **描述:** 获取多个伺服电机的电流

- **返回:** 各舵机的电流读数列表（`list[int]`）。未收到有效数据时返回 `None`。

#### `get_servos_status()`

- **描述:** 获取多个伺服电机的所有状态

- **返回:** 按舵机顺序排列的状态列表。每项为 `0`（无错误）或从 0 开始的错误位编号列表，例如 `[1, 3]`。未收到有效数据时返回 `None`。

#### `get_servos_protect_current()`

- **描述:** 获得多个伺服电机保护电流

- **返回:** 各舵机的保护电流值列表（`list[int]`）。未收到有效数据时返回 `None`。

#### `set_servo_enabled(joint_id, state)`

- **描述:** 设置伺服电机转矩开关

- **参数:**

  - **joint_id (int): 0-254 254-all**

  - **state: 0/1**
    - **1: 聚焦**
    - **0: 释放**

- **返回:** `None`。发送指令后不等待回包。

### 4. 伺服电机系统参数修改

#### `set_servo_p(servo_id, data)`

- **描述:** 设置指定伺服电机的位置环 P 的比例系数

- **参数:**

  - **servo_id (int): 0-254**

  - **data (int): 0-254**

- **返回:** `None`。发送指令后不等待回包。

#### `get_servo_p(servo_id)`

- **描述:** 读取指定伺服电机的位置环P比例因子

- **参数:**

  - **servo_id (int): 0-254**

- **返回:** 指定舵机的位置环 P 系数（`int`）。未收到有效数据时返回 `None`。

#### `set_servo_i(servo_id, data)`

- **描述:** 设置指定伺服电机的位置环I比例系数

- **参数:**

  - **servo_id (int): 0 - 254**

  - **data (int): 0 - 254**

- **返回:** `None`。发送指令后不等待回包。

#### `get_servo_i(servo_id)`

- **描述:** 读取指定伺服电机的位置环I比例系数

- **返回:** 指定舵机的位置环 I 系数（`int`）。未收到有效数据时返回 `None`。

#### `set_servo_d(servo_id, data)`

- **描述:** 设置指定伺服电机的位置环D比例系数

- **参数:**

  - **servo_id (int): 0-254**

  - **data (int): 0-254**

- **返回:** `None`。发送指令后不等待回包。

#### `get_servo_d(servo_id)`

- **描述:** 读取指定伺服电机的位置环D比例系数

- **参数:**

  - **servo_id (int): 0-254**

- **返回:** 指定舵机的位置环 D 系数（`int`）。未收到有效数据时返回 `None`。

#### `set_servo_cw(servo_id, data)`

- **描述:** 设置指定伺服电机的编码器顺时针不灵敏区

- **参数:**

  - **servo_id (int): 0 - 254**

  - **data (int): 0 - 32**

- **返回:** `None`。发送指令后不等待回包。

#### `get_servo_cw(servo_id)`

- **描述:** 读取指定伺服电机的编码器顺时针不灵敏区

- **参数:**

  - **servo_id (int): 0 - 254**

- **返回:** 指定舵机的顺时针不灵敏区设置值（`int`）。未收到有效数据时返回 `None`。

#### `set_servo_cww(servo_id, data)`

- **描述:** 设置指定伺服电机的编码器逆时针不灵敏区

- **参数:**

  - **servo_id (int): 0 - 254**

  - **data (int): 0 - 32**

- **返回:** `None`。发送指令后不等待回包。

#### `get_servo_cww(servo_id)`

- **描述:** 读取指定伺服电机的编码器逆时针不灵敏区

- **参数:**

  - **servo_id (int): 0 - 254**

- **返回:** 指定舵机的逆时针不灵敏区设置值（`int`）。未收到有效数据时返回 `None`。

#### `set_servo_system_data(servo_id, addr, data, mode)`

- **描述:** 设置指定伺服电机的系统参数

- **参数:**

  - **servo_id (int): 0 - 254:**

  - **addr (int):**

  - **data (int): 0 - 4096**

  - **mode (int): 1 - data 1byte. 2 - data 2byte**

- **返回:** `None`。发送指令后不等待回包。

#### `get_servo_system_data(servo_id, addr, mode)`

- **描述:** 读取指定伺服电机的系统参数

- **参数:**

  - **servo_id (int): 0 - 254**

  - **addr (int):**

  - **mode (int): 1 - data 1byte. 2 - data 2byte**

- **返回:** 从指定舵机的目标地址读取的参数值（`int`）。未收到有效数据时返回 `None`。

#### `restore_servo_system_param(servo_id)`

- **描述:** 恢复指定舵机的系统参数。
- **参数:** `servo_id`（`int`）为舵机编号，范围为 1 至 8。
- **返回:** `None`。发送指令后不等待回包。

### 5. IO 控制

#### `set_master_out_io_state(io_number, status)`

- **描述:** 设置主控引脚状态

- **参数:**

  - **io_number: 1 - 2**

  - **status: 0/1; 0: 低电平; 1: 高电平. 默认: 1**

- **返回:** `None`。发送指令后不等待回包。

#### `get_master_in_io_state(io_number)`

- **描述:** 读取主控引脚状态

- **参数:**

  - **io_number (int): 1 - 2**

- **返回:** `1` 表示高电平，`0` 表示低电平。未收到有效数据时返回 `None`。

#### `set_tool_out_io_state(io_number, status)`

- **描述:** 设置末端引脚状态

- **参数:**

  - **io_number (int): 1 - 2**

  - **status: 0/1; 0: 低电平; 1: 高电平. 默认: 1**

- **返回:** `None`。发送指令后不等待回包。

#### `get_tool_in_io_state(io_number)`

- **描述:** 读取末端引脚状态

- **参数:**

  - **io_number (int): 1 - 2**

- **返回:** `1` 表示高电平，`0` 表示低电平。未收到有效数据时返回 `None`。

### 6. Atom 控制

#### `set_tool_led_color(r, g, b)`

- **描述:** 设置 Atom LED 颜色

- **参数:**

  - **r: 0-255**

  - **g: 0-255**

  - **b: 0-255**

- **返回:** `None`。发送指令后不等待回包。

#### `is_tool_btn_clicked()`

- **描述:** 读取 Atom 按下状态

- **返回:** `MyArmM` 返回单个按键状态（`int`），`MyArmC` 返回所选按键的状态列表（`list[int]`）。`1` 表示按下，`0` 表示未按下。未收到有效数据时返回 `None`。

# MyArmM

> 只有`MyArmM`接口可用

### 1. 关节伺服控制

#### `set_joint_angle(joint_id, angle, speed)`

- **描述:** 将各个关节设置为移动到目标角度

- **参数:**

  - **joint_id (int) : 0 - 254**

  - **angle (int) : 0 - 254**

  - **speed (int) : 1 - 100**

- **返回:** `None`。发送指令后不等待回包。

#### `set_joints_angle(angles, speed)`

- **描述:** 将所有关节设置为移动到目标角度

- **参数:**

  - **angles (list[int]):  0 - 254**

  - **speed (int): 0 - 100**

- **返回:** `None`。发送指令后不等待回包。

#### `is_robot_moving()`

- **描述:** 查看机器人是否在移动

- **返回:** `1` 表示正在运动，`0` 表示静止。未收到有效数据时返回 `None`。

#### `stop_robot()`

- **描述:** 机器人停止移动

- **返回:** `None`。发送指令后不等待回包。

### 2. 伺服电机控制

#### `set_servo_encoder(servo_id, encoder, speed)`

- **描述:** 将单个电机运动设置为目标编码器电位值

- **参数:**

  - **servo_id: (int) 0 - 254**

  - **encoder: (int) 0 - 4095**

  - **speed: (int) 1 - 100**

- **返回:** `None`。发送指令后不等待回包。

#### `set_servos_encoder(positions, speed)`

- **描述:** 设置移动到目标的多个电机的编码器电位值

- **参数:**

  - **positions (list[int * 8]): 0 - 4095:**

  - **speed (int): 1 - 100:**

- **返回:** `None`。发送指令后不等待回包。

#### `set_servos_encoder_drag(encoders, speeds)`

- **描述:** 将多个具有指定速度的伺服电机设置为目标编码器电位值

- **返回:** `None`。发送指令后不等待回包。

### 3. IO 控制
#### `get_assist_in_io_state(io_number)`

- **描述:** 获取辅助引脚状态

- **参数:**

  - **io_number (int): 1 - 6**

- **返回:** 辅助输入引脚的电平列表（`list[int]`），例如 `[1]` 表示高电平，`[0]` 表示低电平。未收到有效数据时返回 `None`。

#### `set_assist_out_io_state(io_number, status)`

- **描述:** 设置辅助引脚状态

- **参数:**

  - **io_number: 1 - 6**

  - **status: 0/1; 0: 低电平; 1: 高电平. 默认: 1**

- **返回:** `None`。发送指令后不等待回包。

### 4. SD 卡检测

#### `is_sd_insert()`

- **描述:** 检查 SD 卡是否已插入。
- **返回:**
  - `1`：已插入。
  - `0`：未插入。
  - `None`：未收到有效数据。
