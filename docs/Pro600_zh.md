# myCobot Pro 600 Python API（ElephantRobot）

本页适用于运行 TCP 字符串服务的控制器。通过 `from pymycobot import ElephantRobot` 导入客户端。

本页收录 Pro 600 文档中的公开方法及基于这些指令实现的客户端功能。连接前，请确认机器人端的 TCP 服务已启动。

## 连接并读取关节角度

`ElephantRobot(host, port, debug=False)` 创建客户端实例。`host` 为机器人 IP 或主机名，`port` 为服务端口（示例使用 5001），`debug=True` 打印通信日志。需要 NumPy。将示例地址替换为实际地址。此示例只读取状态，不使能或移动机械臂。

- **参数：**
  - `host` (`str`)：机器人 IP 地址或主机名。
  - `port` (`int`)：TCP 服务端口，例如 5001。
  - `debug` (`bool`)：是否打印通信日志，默认值为 `False`。

```python
from pymycobot import ElephantRobot

robot = ElephantRobot("192.168.137.182", 5001)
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

以下方法通过 `robot` 实例调用。返回值为 Python 结果。`None` 表示没有向调用方返回结果，不能据此判断执行成功。等待回复超时（10 秒）或回复格式不符时，文本结果可能为空串。发送、连接及数据解析异常仍可能抛出。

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

#### `state_check()`

- **功能：** 检查是否使能。
- **返回值：** `bool`，无有效回复也可能为 `False`。

#### `check_running()`

- **功能：** 检查是否运动中。
- **返回值：** `bool`，无有效回复也可能为 `False`。

#### `read_next_error()`

- **功能：** 读取下一条错误。空串也可能表示队列已空。
- **返回值：** `str` 回复内容，超时 `""`。

#### `clear_all_errors()`

- **功能：** 逐条读取错误，收到空串即停止，超时也会结束。
- **返回值：** `None`。

### 2. 关节与坐标运动

角度单位为度。位姿为 `[x, y, z, rx, ry, rz]`，平移用毫米，旋转用度。整组运动和点动的速度参数为 0～2000。点动方向 `-1` 负向、`0` 停止、`1` 正向。轴名为 `X/Y/Z/RX/RY/RZ`。

```python
from pymycobot.elephantrobot import JogMode
```

#### `get_angles()`

- **功能：** 读取 J1～J6 角度（°）。
- **返回值：** 由六个浮点数组成的列表。解析失败时返回 `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`。
- **注意：** 不要将解析失败时的返回值作为运动目标。

#### `write_angles(angles, speed)`

- **功能：** 发送六个关节角度和速度。
- **参数：**
  - `angles` (`list[float]`)：按 J1～J6 排列的六个角度（°）。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。
- **关节范围（°）：** J1 [−180, 180], J2 [−270, 90], J3 [−150, 150], J4 [−260, 80], J5 [−168, 168], J6 [−174, 174].

#### `write_angle(joint, value, speed)`

- **功能：** 先读取全部角度，再修改索引 0～5 的角度。读取失败则跳过。
- **参数：**
  - `joint` (`int`)：关节索引 0～5，依次对应 J1～J6。
  - `value` (`float`)：目标关节角度（°）。
  - `speed` (`int`)：运动速度 0～2000。
- **返回值：** `None`。
- **注意：** 关节范围见 `write_angles()`。例如索引 `0` 对应 J1。

#### `get_coords()`

- **功能：** 读取末端位姿。
- **返回值：** 由六个浮点数组成的列表。解析失败时返回 `[-1.0, -2.0, -3.0, -4.0, -1.0, -1.0]`。
- **注意：** 不要将解析失败时的返回值作为运动目标。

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
- **注意：** 该方法在客户端比较一次读数，不会等待运动完成。传入 `JogMode` 枚举成员，不能直接传整数。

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

- **功能：** 设置负载参数 0.0～2.0 kg。
- **参数：**
  - `payload` (`float`)：负载参数 0.0～2.0 kg。
- **返回值：** `None`。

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
  - `pin_number` (`int`)：底座输入 0～5，末端输入 16。
- **返回值：** `0` 低，`1` 高，转换失败 `-9999`。

#### `get_digital_out(pin_number)`

- **功能：** 读取数字输出引脚。
- **参数：**
  - `pin_number` (`int`)：底座输出 0～5，末端输出 16、17。
- **返回值：** `0` 低，`1` 高，转换失败 `-9999`。

#### `set_digital_out(pin_number, pin_signal)`

- **功能：** 设置引脚电平，0 低，1 高。
- **参数：**
  - `pin_number` (`int`)：底座输出 0～5，末端输出 16、17。
  - `pin_signal` (`int`)：0 低电平，1 高电平。
- **返回值：** `None`。

### 6. 程序与变量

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
- **注意：** 先调用 `program_open()` 并确认返回 `0`。启动成功不代表程序已运行完毕。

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

参考资料：[Pro 600 Python 二次开发](https://docs.elephantrobotics.com/docs/pro600-cn/2-serialproduct/2.3-myCobot_Pro_600/2.3.6-PythonSecondaryDevelopment.html) · [Pro 600 Socket API](https://docs.elephantrobotics.com/docs/pro600-cn/2-serialproduct/2.3-myCobot_Pro_600/2.3.5-Socket%20API%20InterfaceDescription.html)
