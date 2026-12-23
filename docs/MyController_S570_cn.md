# myController S570 Python API

## 使用前准备

- 使用包含 `Exoskeleton` 和 `ExoskeletonSocket` 的 `pymycobot` 版本。
- 串口连接使用实际的端口名，波特率为 1,000,000。
- Wi-Fi 连接需要电脑能够访问 S570。默认地址为 `192.168.4.1`，TCP 端口为 `80`。

## API 使用介绍

### 1. 连接设备

选择串口或 Wi-Fi 连接。两种连接方式使用相同的设备接口。

```python
from pymycobot import Exoskeleton, ExoskeletonSocket

# 串口连接。请将 COM5 替换为实际端口。
s570 = Exoskeleton(port="COM5", timeout=1.0, debug=False)

# Wi-Fi 连接。使用这一行时替换上面的串口连接。
# s570 = ExoskeletonSocket(ip="192.168.4.1", port=80, timeout=1.0, debug=False)

print(s570.get_all_data())
```

#### `Exoskeleton(port, timeout=1.0, debug=False)`

- **功能** 通过串口连接 S570。
- **参数**
  - `port` 为串口名或设备路径，例如 `COM5`。
  - `timeout` 为读取超时，单位为秒，默认 `1.0`。
  - `debug` 控制调试日志，默认 `False`。
- **返回值** 串口连接对象。

#### `ExoskeletonSocket(ip="192.168.4.1", port=80, timeout=1.0, debug=False)`

- **功能** 通过 Wi-Fi 连接 S570。
- **参数**
  - `ip` 为 S570 的 IP 地址，默认 `192.168.4.1`。
  - `port` 为 TCP 端口，默认 `80`。
  - `timeout` 为读取超时，单位为秒，默认 `1.0`。
  - `debug` 控制调试日志，默认 `False`。
- **返回值** Wi-Fi 连接对象。

### 2. 双臂和关节数据

#### `get_all_data()`

- **功能** 读取双臂数据。
- **返回值** `[左臂数据, 右臂数据]`。每个单臂列表依次包含 J1～J7 的角度、Atom 按钮、摇杆按钮、按钮 1、按钮 2、摇杆 X 和 Y。角度单位为度。固件提供末端坐标时，列表末尾追加 `x, y, z, rx, ry, rz`。

#### `get_arm_data(arm)`

- **功能** 读取指定臂的数据。
- **参数** `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
- **返回值** 单臂数据列表，字段顺序与 `get_all_data()` 中的单臂列表一致。

#### `get_joint_data(arm, id)`

- **功能** 读取指定臂的单个关节角度。
- **参数**
  - `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
  - `id` 为关节号，取整数 `1`～`7`。
- **返回值** 关节角度，单位为度。

#### `set_zero(arm, id)`

- **功能** 将指定关节的当前位置设为零点。
- **参数**
  - `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
  - `id` 为关节号，取整数 `1`～`7`。
- **返回值** 十六进制应答字符串，例如 `"01"`。

### 3. Atom 显示

#### `set_color(arm, red, green, blue)`

- **功能** 设置指定臂 Atom 的 RGB 颜色。
- **参数**
  - `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
  - `red`、`green` 和 `blue` 分别为红、绿、蓝分量，各取整数 `0`～`255`。
- **返回值** 十六进制应答字符串，例如 `"01"`。

#### `set_atom_matrix(arm)`

- **功能** 设置指定臂 Atom 的点阵显示。
- **参数** `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
- **返回值** 十六进制应答字符串，例如 `"01"`。

### 4. 固件版本

#### `get_basic_version()`

- **功能** 读取 Basic 固件的主次版本。
- **返回值** 浮点数，例如 `1.1`。

#### `get_basic_patch_version()`

- **功能** 读取 Basic 固件的修正版本。
- **返回值** 整数，例如固件版本 `1.1.0` 的修正版本为 `0`。旧固件未提供该字段时返回 `None`。

#### `get_atom_version(arm)`

- **功能** 读取指定臂 Atom 固件的主次版本。
- **参数** `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
- **返回值** 浮点数，例如 `1.1`。

#### `get_atom_patch_version(arm)`

- **功能** 读取指定臂 Atom 固件的修正版本。
- **参数** `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
- **返回值** 整数。旧固件未提供该字段时返回 `None`。

#### `get_joint_firmware_version(arm, joint_id)`

- **内部接口** 仅供内部使用。
- **功能** 读取指定关节的 GD32 固件版本。
- **参数**
  - `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
  - `joint_id` 为关节号，取整数 `1`～`7`。
- **返回值** 成功时返回版本字符串，例如 `"3.10"`。读取超时、回包无效或固件返回 `00 00` 失败占位值时，返回整数 `-1`。

### 5. 磁片诊断

#### `set_magnetic_diagnostic_enabled(arm, enabled)`

- **内部接口** 仅供内部使用。
- **功能** 设置指定臂全部 7 个关节的磁片诊断开关。
- **参数**
  - `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
  - `enabled` 为开关值，整数 `0` 表示关闭，`1` 表示开启。
- **返回值** 固件确认的开关值 `0` 或 `1`。

#### `get_magnetic_diagnostic_enabled(arm)`

- **内部接口** 仅供内部使用。
- **功能** 读取指定臂的磁片诊断开关。
- **参数** `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
- **返回值** 按 J1～J7 排列的 7 个开关值。`0` 也可能表示固件读取该关节失败。

#### `get_magnetic_diagnostic_data(arm)`

- **内部接口** 仅供内部使用。
- **使用条件** 先调用 `set_magnetic_diagnostic_enabled(arm, 1)` 开启该臂诊断。
- **功能** 读取指定臂的磁片诊断数据。
- **参数** `arm` 为臂号，整数 `1` 表示左臂，`2` 表示右臂。
- **返回值** 按 J1～J7 排列的 7 个 `(status, agc, magnitude)` 元组。未开启或读取失败的关节返回 `(0, 0, 0)`。
  - `status` 的 bit 5 表示检测到磁铁，bit 4 表示磁场偏弱，bit 3 表示磁场偏强。
  - `agc` 为自动增益读数。
  - `magnitude` 为由高、低字节组成的无符号磁力值。

### 6. 返回值、异常和调试日志

- **返回值** 超时或收到无效回包时，`get_joint_firmware_version()` 返回 `-1`，其他设备接口返回 `None`。判断修正版本或诊断开关是否有返回值时使用 `result is None`，因为 `0` 是有效值。
- **异常** SDK 主动拒绝无效参数时抛出 `ExoskeletonDataException`。该异常继承自 `ValueError`，消息包含类名、参数名、允许值和收到的值。
- **调试日志** 构造时传入 `debug=True` 可记录十六进制收发帧、读取超时和无效帧原因。默认日志显示完整的 `DEBUG`，模块名分别为 `pymycobot.exoskeleton` 和 `pymycobot.exoskeletonsocket`。应用已有日志处理器时，SDK 沿用现有配置。
