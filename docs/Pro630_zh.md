# myCobot Pro 630 Python API（ElephantRobot）

本页适用于运行 TCP 字符串服务的控制器。通过 `from pymycobot import ElephantRobot` 导入客户端。

## 连接并读取关节角度

`ElephantRobot(host, port, debug=False)` 创建客户端实例。`host` 为机器人 IP 或主机名，`port` 为服务端口（示例使用 5001），`debug=True` 打印通信日志。需要 NumPy。将示例地址替换为实际地址。此示例只读取状态，不使能或移动机械臂。

- **参数：**
  - `host` (`str`)：机器人 IP 地址或主机名。
  - `port` (`int`)：TCP 服务端口，例如 5001。
  - `debug` (`bool`)：是否打印通信日志，默认值为 `False`。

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

表中各方法通过 `robot` 实例调用。返回值为 Python 结果。`None` 表示没有向调用方返回结果，不能据此判断执行成功。等待回复超时（10 秒）或回复格式不符时，文本结果可能为空串。发送、连接及数据解析异常仍可能抛出。

## Python API 使用说明

### 1. 连接与状态

#### `get_ip()`

- **功能：** 读取当前连接目标。
- **返回值：** `(host, port)` 元组。

#### `set_ip(host, port)`

- **功能：** 设置机器人 Socket 服务器的地址和端口。
- **参数：**
  - `host` (`str`)：机器人 IP 地址或主机名。
  - `port` (`int`)：TCP 服务端口，例如 5001。
- **返回值：**
  - `True`：成功。
  - `False`：失败。
- **注意：** 连接期间不能修改地址或端口。

#### `start_client()`

- **功能：** 建立 TCP 连接。
- **返回值：**
  - `True`：成功。
  - `False`：失败。

#### `stop_client()`

- **功能：** 关闭套接字。重连时新建实例。
- **返回值：** `None`。

#### `detect_robot()`

- **功能：** 读取机型编号。
- **返回值：** `int`，转换失败 `-9999`。

#### `start_robot()`

- **功能：** 请求启动并使能，随后用 state_check() 核实。
- **返回值：** 正常返回时固定为 `True`，未校验应答。

#### `recover_robot()`

- **功能：** 碰撞原因排除后重新请求启动。
- **返回值：** 正常返回时固定为 `True`，未校验应答。

#### `is_power_on()`

- **功能：** 检查上电状态。
- **返回值：** `bool`，无有效回复也可能为 `False`。

#### `state_check()`

- **功能：** 检查是否使能。
- **返回值：** `bool`，无有效回复也可能为 `False`。

#### `check_running()`

- **功能：** 检查是否运动中。
- **返回值：** `bool`，无有效回复也可能为 `False`。

#### `is_collision_detected()`

- **功能：** 检查碰撞输入。
- **返回值：** `bool`，无有效回复也可能为 `False`。

#### `get_robot_state()`

- **功能：** 读取状态位，从左起第 0 位为电源，第 11 位为运动使能。
- **返回值：** `str`，正常为 64 个二进制字符，超时 `""`。

#### `read_next_error()`

- **功能：** 读取下一条错误。空串也可能表示队列已空。
- **返回值：** `str` 回复内容，超时 `""`。

#### `clear_all_errors()`

- **功能：** 逐条读取错误，收到空串即停止，超时也会结束。
- **返回值：** `None`。

#### `get_joint_loss_pkg(joint_number)`

- **功能：** 读取关节丢包数，传 Joint 枚举。
- **参数：**
  - `joint_number` (`Joint`)：关节枚举 Joint.J1～Joint.J6。
- **返回值：** `int`，转换失败 `-9999`。


### 2. 关节与坐标运动

角度单位为度。位姿为 `[x, y, z, rx, ry, rz]`，平移用毫米，旋转用度。整组运动和点动的速度参数为 0～2000。点动方向 `-1` 负向、`0` 停止、`1` 正向。轴名为 `X/Y/Z/RX/RY/RZ`。

```python
from pymycobot.pro630common import Joint, Axis
from pymycobot.elephantrobot import JogMode
```

#### `get_angles()`

- **功能：** 读取 J1～J6 角度（°）。
- **返回值：** 由六个浮点数组成的列表。解析失败时返回 `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`。
- **注意：** 不要将解析失败时的返回值作为运动目标。

#### `get_angle(joint)`

- **功能：** 读取单关节角度（°），如 Joint.J1。
- **参数：**
  - `joint` (`Joint`)：关节枚举 Joint.J1～Joint.J6。
- **返回值：** `float`，转换失败 `-9999.99`。

#### `write_angles(angles, speed)`

- **功能：** 发送六个关节角度和速度。
- **参数：**
  - `angles` (`list[float]`)：按 J1～J6 排列的六个角度（°）。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。

#### `write_angle(joint, value, speed)`

- **功能：** 先读取全部角度，再修改索引 0～5 的角度。读取失败则跳过。
- **参数：**
  - `joint` (`int`)：关节索引 0～5，依次对应 J1～J6。
  - `value` (`float`)：目标关节角度（°）。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。

#### `get_coords()`

- **功能：** 读取末端位姿。
- **返回值：** 由六个浮点数组成的列表。解析失败时返回 `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`。
- **注意：** 不要将解析失败时的返回值作为运动目标。

#### `get_coord(axis)`

- **功能：** 读取单轴值，如 Axis.X。
- **参数：**
  - `axis` (`Axis`)：坐标轴枚举 Axis.X、Axis.Y、Axis.Z、Axis.RX、Axis.RY 或 Axis.RZ。
- **返回值：** `float`，转换失败 `-9999.99`。

#### `write_coords(coords, speed)`

- **功能：** 发送六维目标位姿和速度。
- **参数：**
  - `coords` (`list[float]`)：六维位姿 [x, y, z, rx, ry, rz]，单位为 mm 和 °。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。

#### `write_coord(axis, value, speed)`

- **功能：** 先读取位姿，再修改索引 0～5 的值。读取失败则跳过。
- **参数：**
  - `axis` (`int`)：轴索引 0～5，依次对应 X、Y、Z、RX、RY、RZ。
  - `value` (`float`)：目标轴值，平移用 mm，旋转用 °。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。

#### `is_in_position(coords, jog_mode)`

- **功能：** 比较当前关节角度或位姿与目标值。
- **参数：**
  - `coords` (`list[float]`)：六个关节角度（°）或六维位姿（mm、°），与 jog_mode 对应。
  - `jog_mode` (`JogMode`)：JogMode.JOG_JOINT 比较关节角度，JogMode.JOG_TELEOP 比较位姿。
- **返回值：** `True` 表示到位，`False` 表示未确认到位。模式类型错误时抛出 `TypeError`。

#### `jog_angle(joint_str, direction, speed)`

- **功能：** 关节点动，joint_str 为 J1～J6 字符串。
- **参数：**
  - `joint_str` (`str`)：关节名 J1～J6。
  - `direction` (`int`)：-1 负向，0 停止，1 正向。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。

#### `jog_coord(axis_str, direction, speed)`

- **功能：** 坐标点动，axis_str 为轴名字符串。
- **参数：**
  - `axis_str` (`str`)：轴名 X、Y、Z、RX、RY 或 RZ。
  - `direction` (`int`)：-1 负向，0 停止，1 正向。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。

#### `jog_relative(joint_id, angle, speed, mode)`

- **功能：** 控制关节或坐标轴按指定增量移动。
- **参数：**
  - `joint_id` (`str`)：关节名 J1～J6 或坐标轴名 X、Y、Z、RX、RY、RZ。
  - `angle` (`float`)：有符号增量，平移用 mm，旋转用 °。
  - `speed` (`int`)：运动速度 0～2000。
  - `mode` (`int`)：0 坐标模式，1 关节模式。
- **返回值：** `str` 回复内容，超时 `""`。

#### `task_stop()`

- **功能：** 请求停止当前任务。
- **返回值：** `None`。

#### `command_wait_done()`

- **功能：** 等待控制器回复任务完成指令，超时也会返回。
- **返回值：** `None`。

#### `wait(seconds)`

- **功能：** 请求控制器等待指定秒数。
- **参数：**
  - `seconds` (`int`)：等待秒数。
- **返回值：** `None`。

#### `set_free_move_mode(on=True)`

- **功能：** 开启或关闭自由拖动模式。
- **参数：**
  - `on` (`bool`)：True 开启自由拖动，False 关闭，默认值为 `True`。
- **返回值：** `None`。


### 3. 速度与负载

#### `get_speed()`

- **功能：** 读取当前速度。
- **返回值：** `float`，转换失败 `-9999.99`。

#### `set_speed(percentage)`

- **功能：** 设置速度百分比 0～100。
- **参数：**
  - `percentage` (`int`)：速度百分比 0～100。
- **返回值：** `None`。

#### `send_feed_override(override)`

- **功能：** 设置进给倍率 0～100，对应 set_feed_rate。
- **参数：**
  - `override` (`int`)：进给倍率百分比 0～100。
- **返回值：** `int`，成功 `0`，转换失败 `-9999`。

#### `get_acceleration()`

- **功能：** 读取加速度设置。
- **返回值：** `int`，转换失败 `-9999`。

#### `set_acceleration(acceleration)`

- **功能：** 设置加速度整数值。
- **参数：**
  - `acceleration` (`int`)：加速度设置值。
- **返回值：** `None`。

#### `set_payload(payload)`

- **功能：** 设置负载参数 0.0～2.0。
- **参数：**
  - `payload` (`float`)：负载参数 0.0～2.0。
- **返回值：** `None`。

#### `get_payload()`

- **功能：** 读取负载参数。
- **返回值：** `float`，转换失败 `-9999.99`。

#### `set_carte_torque_limit(axis_str, value)`

- **功能：** 设置指定坐标轴的力矩限制，传轴名和限值。
- **参数：**
  - `axis_str` (`str`)：轴名 X、Y、Z、RX、RY 或 RZ。
  - `value` (`float`)：指定轴的力矩限制值。
- **返回值：** `None`。

#### `set_upside_down(up_down)`

- **功能：** 设置机械臂的安装方向。
- **参数：**
  - `up_down` (`bool`)：True 发送 0，False 发送 1。
- **返回值：** `None`。
- **注意：** 当前实现将 `True` 编码为 `0`，将 `False` 编码为 `1`。按 GitBook 的 Socket 定义，这与 Python 源码注释相反。改变安装方向前请确认控制器版本及实际安装方式。


### 4. 工具坐标

传入长度为 6 的 NumPy 数组。以下示例只更新本地变换矩阵，零偏移表示工具坐标系与法兰坐标系重合。

```python
import numpy as np

robot.tool_matrix = robot.set_tool_reference(np.zeros(6))
```

#### `set_tool_reference(tool_reference)`

- **功能：** 根据工具偏移计算变换矩阵。
- **参数：**
  - `tool_reference` (`numpy.ndarray`)：六维工具偏移 [x, y, z, rx, ry, rz]（mm、°）。
- **返回值：** 4×4 `numpy.ndarray`。
- **注意：** 该方法不会更新实例的 `tool_matrix`。请按本节示例保存返回的矩阵。

#### `get_tool_coords()`

- **功能：** 利用当前工具矩阵转换法兰位姿。先确认法兰数据有效。
- **返回值：** 长度为 6 的 `numpy.ndarray`。

#### `write_tool_coords(tool_coords, speed)`

- **功能：** 将工具目标位姿转换为法兰位姿并发送。
- **参数：**
  - `tool_coords` (`numpy.ndarray`)：工具目标位姿 [x, y, z, rx, ry, rz]（mm、°）。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。


### 5. 输入输出

数字引脚按控制器配置选择。GitBook 示例中底座为 0～5，末端输入为 16，末端输出为 16、17。

#### `get_digital_in(pin_number)`

- **功能：** 读取数字输入引脚。
- **参数：**
  - `pin_number` (`int`)：引脚编号 0～63，物理引脚映射取决于控制器。
- **返回值：** `0` 低，`1` 高，转换失败 `-9999`。

#### `get_digital_out(pin_number)`

- **功能：** 读取数字输出引脚。
- **参数：**
  - `pin_number` (`int`)：引脚编号 0～63，物理引脚映射取决于控制器。
- **返回值：** `0` 低，`1` 高，转换失败 `-9999`。

#### `set_digital_out(pin_number, pin_signal)`

- **功能：** 设置引脚电平，0 低，1 高。
- **参数：**
  - `pin_number` (`int`)：引脚编号 0～63，物理引脚映射取决于控制器。
  - `pin_signal` (`int`)：0 低电平，1 高电平。
- **返回值：** `None`。

#### `get_analog_in(pin_number)`

- **功能：** 读取模拟输入通道。
- **参数：**
  - `pin_number` (`int`)：引脚编号 0～63，物理引脚映射取决于控制器。
- **返回值：** `float`，转换失败 `-9999.99`。

#### `get_analog_out(pin_number)`

- **功能：** 读取模拟输出通道。
- **参数：**
  - `pin_number` (`int`)：引脚编号 0～63，物理引脚映射取决于控制器。
- **返回值：** `float`，转换失败 `-9999.99`。

#### `set_analog_out(pin_number, pin_value)`

- **功能：** 写入模拟输出，通道和值均转换为整数。
- **参数：**
  - `pin_number` (`int`)：引脚编号 0～63，物理引脚映射取决于控制器。
  - `pin_value` (`float`)：模拟输出值，发送前转换为整数。
- **返回值：** `None`。

#### `get_joint_current(joint_number)`

- **功能：** 读取关节电流，索引 0～5。
- **参数：**
  - `joint_number` (`int`)：关节索引 0～5，依次对应 J1～J6。
- **返回值：** `float`，转换失败 `-9999.99`。


### 6. 文件与程序

#### `upload_file(local_filename, remote_filename)`

- **功能：** 将本地文件上传到指定远程路径。
- **参数：**
  - `local_filename` (`str`)：本地源文件路径。
  - `remote_filename` (`str`)：控制器上的文件路径。
- **返回值：** `str` 回复内容，超时 `""`。

#### `read_text_file(remote_filename)`

- **功能：** 读取远程文本文件内容。
- **参数：**
  - `remote_filename` (`str`)：控制器上的文件路径。
- **返回值：** `str` 回复内容，超时 `""`。

#### `program_open(file_path)`

- **功能：** 打开控制器上的程序文件。
- **参数：**
  - `file_path` (`str`)：控制器上的程序文件路径。
- **返回值：** `int`，成功 `0`，转换失败 `-9999`。

#### `program_run(start_line)`

- **功能：** 从指定行开始运行程序，0 表示从头开始。
- **参数：**
  - `start_line` (`int`)：起始行号，0 表示从头开始。
- **返回值：** `int`，成功 `0`，转换失败 `-9999`。

#### `assign_variable(var_name, var_value)`

- **功能：** 写入程序变量。字符串值需自带双引号。
- **参数：**
  - `var_name` (`str`)：程序变量名。
  - `var_value` (`str`)：变量值的文本表示，字符串需包含双引号。
- **返回值：** `None`。

#### `get_variable(var_name)`

- **功能：** 按名称读取变量，保留文本格式。
- **参数：**
  - `var_name` (`str`)：程序变量名。
- **返回值：** `str` 回复内容，超时 `""`。


### 7. 夹爪与电动夹爪

#### `set_gripper_mode(mode)`

- **功能：** 切换夹爪通信模式。
- **参数：**
  - `mode` (`int`)：0 为 RS-485，1 为 IO。
- **返回值：** `str` 回复内容，超时 `""`。
- **注意：** 从 RS-485 切回 IO 需要重启夹爪。

#### `set_gripper_enabled(enabled)`

- **功能：** 设置配件使能状态。
- **参数：**
  - `enabled` (`int`)：1 使能，0 禁用。
- **返回值：** `str` 回复内容，超时 `""`。

#### `set_gripper_state(state, speed)`

- **功能：** 控制夹爪张开或闭合。
- **参数：**
  - `state` (`int`)：0 张开，1 闭合。
  - `speed` (`int`)：配件运动速度 1～100。
- **返回值：** `str` 回复内容，超时 `""`。

#### `set_gripper_value(value, speed)`

- **功能：** 设置开度 0～100，速度 1～100。
- **参数：**
  - `value` (`int`)：目标位置 0～100。
  - `speed` (`int`)：配件运动速度 1～100。
- **返回值：** `str` 回复内容，超时 `""`。

#### `set_gripper_calibrate()`

- **功能：** 校准夹爪零位。
- **返回值：** `str` 回复内容，超时 `""`。

#### `init_ele_gripper()`

- **功能：** 初始化电动夹爪。
- **返回值：** `str` 回复内容，超时 `""`。

#### `set_ele_gripper_open()`

- **功能：** 打开电动夹爪。
- **返回值：** `str` 回复内容，超时 `""`。

#### `set_ele_gripper_close()`

- **功能：** 闭合电动夹爪。
- **返回值：** `str` 回复内容，超时 `""`。


### 8. 力控夹爪

`ID` 为必传参数。夹爪默认 ID 为 `14`，修改后请传入新的夹爪 ID。下列夹爪、灵巧手和末端模块接口中，直接转换为整数或浮点数的回复若为空或非数字，可能抛出 `ValueError`。参数越界可能抛出 `MyCobot630ProDataException`。

#### `force_get_firmware(ID)`

- **功能：** 读取主版本。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `float` 版本号或整数 `255`。

#### `force_get_modified(ID)`

- **功能：** 读取修订号。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `force_set_id(ID, value)`

- **功能：** 设置新的夹爪 ID。
- **参数：**
  - `ID` (`int`)：当前夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：新的夹爪 ID，取值范围 1～254。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_get_id(ID)`

- **功能：** 读取夹爪 ID。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `force_set_enabled(ID, value)`

- **功能：** 设置配件使能状态。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：1 使能，0 禁用。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_set_angle(ID, value)`

- **功能：** 设置开度。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：目标位置 0～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_get_angle(ID)`

- **功能：** 读取当前开度。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `force_set_calibrate(ID)`

- **功能：** 校准零位。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_get_gripper(ID)`

- **功能：** 查询抓取状态。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `0` 运动中，`1` 到位，`2` 夹住，`3` 掉落。

#### `force_set_torque(ID, value)`

- **功能：** 设置力矩参数。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：力矩设置值 0～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_get_torque(ID)`

- **功能：** 读取力矩参数。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `force_set_open(ID, value)`

- **功能：** 设置 IO 张开位置。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：目标位置 0～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_get_open(ID)`

- **功能：** 读取 IO 张开位置。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `force_set_close(ID, value)`

- **功能：** 设置 IO 闭合位置。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：目标位置 0～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_get_close(ID)`

- **功能：** 读取 IO 闭合位置。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `force_set_speed(ID, value)`

- **功能：** 设置速度。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：配件运动速度 1～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_get_speed(ID)`

- **功能：** 读取速度。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `force_set_absangle(ID, value)`

- **功能：** 设置绝对位置参数。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：目标位置 0～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `force_pause(ID)`

- **功能：** 暂停夹爪运动。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int` 设备反馈，状态码含义待确认。

#### `force_resume(ID)`

- **功能：** 恢复夹爪运动。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int` 设备反馈，状态码含义待确认。

#### `force_stop(ID)`

- **功能：** 停止夹爪运动。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int` 设备反馈，状态码含义待确认。

#### `froce_get_queuecount(ID)`

- **功能：** 读取队列数量。方法名以 froce 开头。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。


### 9. 三指手

关节参数在源码中拼作 `Jiont`，取值 1～6。`ID` 为必传参数。夹爪默认 ID 为 `14`，修改后请传入新的夹爪 ID。

#### `hand_get_firmware(ID)`

- **功能：** 读取主版本。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `float` 版本号或整数 `255`。

#### `hand_get_modified(ID)`

- **功能：** 读取修订号。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `hand_set_id(ID, value)`

- **功能：** 设置新的夹爪 ID。
- **参数：**
  - `ID` (`int`)：当前夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：新的夹爪 ID，取值范围 1～254。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_get_id(ID)`

- **功能：** 读取夹爪 ID。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `int`。

#### `hand_set_enabled(ID, value)`

- **功能：** 设置配件使能状态。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `value` (`int`)：1 使能，0 禁用。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_set_joint_angle(ID, Jiont, value)`

- **功能：** 设置指定关节位置。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `Jiont` (`int`)：关节编号 1～6，关键字按源码拼写为 Jiont。
  - `value` (`int`)：目标位置 0～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_get_joint_angle(ID, Jiont)`

- **功能：** 读取指定关节位置。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `Jiont` (`int`)：关节编号 1～6，关键字按源码拼写为 Jiont。
- **返回值：** `int`。

#### `hand_set_joint_calibrate(ID, Jiont)`

- **功能：** 校准指定关节。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `Jiont` (`int`)：关节编号 1～6，关键字按源码拼写为 Jiont。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_get_state(ID)`

- **功能：** 查询抓取状态。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `0` 运动中，`1` 到位，`2` 夹住，`3` 掉落。

#### `hand_set_torque(ID, Jiont, value)`

- **功能：** 设置关节力矩参数。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `Jiont` (`int`)：关节编号 1～6，关键字按源码拼写为 Jiont。
  - `value` (`int`)：力矩设置值 0～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_get_torque(ID, Jiont)`

- **功能：** 读取关节力矩参数。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `Jiont` (`int`)：关节编号 1～6，关键字按源码拼写为 Jiont。
- **返回值：** `int`。

#### `hand_set_speed(ID, Jiont, value)`

- **功能：** 设置关节速度。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `Jiont` (`int`)：关节编号 1～6，关键字按源码拼写为 Jiont。
  - `value` (`int`)：配件运动速度 1～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_get_speed(ID, Jiont)`

- **功能：** 读取关节速度。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `Jiont` (`int`)：关节编号 1～6，关键字按源码拼写为 Jiont。
- **返回值：** `int`。

#### `hand_set_fullangles(ID, angles, speed)`

- **功能：** 同时设置六个关节的位置和速度。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `angles` (`list[int]`)：六个关节位置，每项 0～100。
  - `speed` (`int`)：配件运动速度 1～100。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_get_fullangles(ID)`

- **功能：** 读取全部关节位置。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** 列表，解析失败 `None`。

#### `hand_set_catch(ID, pose, value, num=0)`

- **功能：** 控制三指手执行指定手势。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
  - `pose` (`int`)：手势编号 0～4。
  - `value` (`int`)：pose 为 4 时取 1～20，其余手势取 0～5。
  - `num` (`int`)：大于 0 时向控制器发送该参数，否则省略，默认值为 `0`。
- **返回值：** `int` 设备反馈，成功示例为 `1`。

#### `hand_get_model(ID)`

- **功能：** 查询左右手。
- **参数：**
  - `ID` (`int`)：夹爪 ID，默认 14，取值范围 1～254。
- **返回值：** `0` 左手，`1` 右手。


### 10. 五指灵巧手

`ID` 为单字节地址（0～255）。五指手使用六个角度值。

#### `get_five_fingers_angles(ID)`

- **功能：** 读取五指手关节角度（°），原始值除以 100 后保留两位小数。
- **参数：**
  - `ID` (`int`)：五指手地址 0～255。
- **返回值：** 浮点列表，空回复或解析结果超过 64 项时为 `255`。

#### `set_five_fingers_angles(ID, angles)`

- **功能：** 按 J1～J6 的顺序发送六个目标角度。
- **参数：**
  - `ID` (`int`)：五指手地址 0～255。
  - `angles` (`list[float]`)：六个关节角度（°），范围见下方说明。
- **返回值：** 正常返回时固定为 `1`，未校验设备回复。
- **注意：** 各关节角度范围如下。

| J1 (°) | J2 (°) | J3 (°) | J4 (°) | J5 (°) | J6 (°) |
|---|---|---|---|---|---|
| 2.26–36.76 | 100.22–178.37 | 97.81–176.06 | 101.38–176.54 | 98.84–174.86 | 0–90 |


### 11. 末端模块

#### `get_end_firmware()`

- **功能：** 读取末端主版本。
- **返回值：** `float`，文本 `"25.5"` 转为整数 `255`。

#### `get_end_modify()`

- **功能：** 读取末端修订号。
- **返回值：** `int`。

#### `get_end_bt_status()`

- **功能：** 读取末端按钮状态。
- **返回值：** `0` 松开，`1` 按下。

#### `set_end_color(red, green, blue)`

- **功能：** 设置末端 RGB 灯颜色。
- **参数：**
  - `red` (`int`)：红色通道 0～255。
  - `green` (`int`)：绿色通道 0～255。
  - `blue` (`int`)：蓝色通道 0～255。
- **返回值：** `int` 设备反馈，成功示例为 `1`。


### 12. 制动与校准

> **维护警告** 仅由具备维护资质的人员操作。松闸前支撑机械臂和负载，避免关节突然下落。标定会改变零位，请先确认校准姿态。

#### `enable_manual_brake_control(enable=True)`

- **功能：** True 开启手动制动控制，False 关闭。两种设置都会依次请求抱紧六个关节。
- **参数：**
  - `enable` (`bool`)：True 开启手动制动控制，False 关闭，默认值为 `True`。
- **返回值：** `None`。

#### `release_joint_brake(joint, release=True)`

- **功能：** 控制指定关节的制动器。
- **参数：**
  - `joint` (`Joint`)：关节枚举 Joint.J1～Joint.J6。
  - `release` (`bool`)：True 松闸，False 抱闸，默认值为 `True`。
- **返回值：** `None`。

#### `set_servos_calibration()`

- **功能：** 将当前姿态标定为零位。控制器将关机，之后需重启并重连。
- **返回值：** `str`，成功为空串，超时也可能为空串。
