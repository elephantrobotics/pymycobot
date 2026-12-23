# 项目变更记录

本文档记录后续会话需要了解的开发变更。正式版本发布历史仍记录在 `CHANGELOG.md` 中。

## 未发布

### 2026-12-23

#### 新增

- S570 串口类 `Exoskeleton` 新增 `open()` 和 `close()`，用于关闭后以原设置重新打开串口，构造时仍自动打开。
- S570 Wi-Fi 类 `ExoskeletonSocket` 新增 `open()` 和 `close()`，构造时自动连接，关闭后使用原 IP、端口和读取超时设置创建新 socket。
- S570 串口和 Wi-Fi 的 `get_magnetic_diagnostic_data()` 支持布尔参数 `output`，默认 `False`，传入 `True` 时逐关节输出中文提示。非布尔值在发帧前抛出 `ExoskeletonDataException`，原始返回值保持不变。同步更新中英文 API 文档。

#### 变更

- 中英文 S570 API 文档补充磁片诊断的开启条件、重新上电或重启后的开关行为，以及新旧磁片的磁力值参考。
- 明确中英文文档中 `set_magnetic_diagnostic_enabled()` 的开启、关闭和无有效回包返回值。
- 在中英文磁片诊断文档说明 `status` 中 `MD`、`ML`、`MH` 的位位置与含义，并补充 `status=51`（`0x33`）的示例及正常状态位和 AGC 参考值。

#### 修复

- S570 串口和 Wi-Fi 的 `set_color()`、`set_zero()` 和 `set_atom_matrix()` 在收到成功应答时返回整数 `1`，读取超时或回包无效时返回 `None`。同步更新中英文 API 文档。
- S570 串口和 Wi-Fi 的 `get_joint_firmware_version()` 在读取超时、回包无效或固件返回 `00 00` 失败占位值时返回整数 `-1`，有效版本继续返回字符串。同步更新中英文 API 文档。

#### 验证

- S570 模拟链路专项测试及 `common_read_regression_test.py`、`test_utils.py` 共 147 项通过，覆盖关节版本读取失败和正常版本解析。
- 新增磁片诊断输出回归用例后，三组离线测试共 163 项通过，覆盖默认静默、正常提示、全零关节、无有效回包，以及非布尔参数在发帧前被拒绝。
- 新增 S570 串口生命周期回归用例，验证构造时自动打开及关闭后重新打开可继续通信。三组离线测试共 164 项通过。
- 新增 S570 Wi-Fi 连接回归用例，验证关闭、连接失败资源清理及重新打开后继续通信。三组离线测试共 165 项通过。
- 新增三个设置接口的应答回归用例，覆盖两种连接的成功、超时和无效回包。三组离线测试共 195 项通过。

### 2026-12-22

#### 新增

- S570 串口和 Wi-Fi 新增 `set_magnetic_diagnostic_enabled()`（`0x09`）、`get_magnetic_diagnostic_enabled()`（`0x0A`）、`get_magnetic_diagnostic_data()`（`0x0B`）和 `get_joint_firmware_version()`（`0x0C`）。
- 新增 `get_basic_patch_version()` 和 `get_atom_patch_version(arm)`，返回整数修正版本号。旧固件未返回修正版本号时返回 `None`。
- S570 串口和 Wi-Fi 构造函数追加 `debug=False`，与 Pro450 共用 `setup_logging(debug)`。开启时记录十六进制收发帧、读取超时、Wi-Fi 对端关闭连接和无效帧原因，并沿用已有日志配置。
- 新增 S570 中文 Python API 文档及文档目录入口，参照 Pro450 按接口列出功能、参数和返回值，覆盖连接、数据读取、固件版本、磁片诊断和调试日志。
- 新增 S570 英文 Python API 文档及目录入口，中英文文档均将三个磁片诊断接口（`0x09`～`0x0B`）和关节固件版本查询（`0x0C`）标为内部接口。

#### 变更

- S570 的 `Exoskeleton` 和 `ExoskeletonSocket` 各自管理连接，并通过 `protocol.xxx` 共用 `exoskeleton_protocol.py` 的指令常量、组帧、收包、校验和解码。`exoskeleton.py` 显式转导出原有常量和协议函数，保留旧导入路径。
- `get_basic_version()` 和 `get_atom_version()` 支持新旧版本回包，并保留主次版本浮点返回值。
- 将 S570 串口和 Wi-Fi 的构造参数及公开 API 文档字符串统一为 Google 风格，说明返回值和参数错误。
- 移除 Wi-Fi 跨模块复用的协议函数和指令常量的前导下划线，消除针对这些引用的 IDE 私有成员访问提示。
- S570 串口和 Wi-Fi 的参数校验由 `error.py` 的 `calibration_parameters()` 处理，移除协议模块中未使用的 `validate_*` 转发函数。参数校验失败抛出继承 `ValueError` 的 `ExoskeletonDataException`，消息包含实际类名、参数名、允许值及收到的值。原有校验规则和组帧时的 `TypeError` 行为保持不变。
- S570 校验使用单个 `class_name` 参数匹配 `Exoskeleton` 或 `ExoskeletonSocket`，并在错误消息中显示同一个类名。
- 共享日志格式显示完整级别名称，例如 `DEBUG` 和 `WARNING`，保留时间戳、模块名和消息布局。

#### 修复

- S570 串口和 Wi-Fi 按帧长度读取响应，校验命令字和帧尾，支持分段到达的回包。读取超时默认 1 秒，可通过构造参数 `timeout` 设置。`get_all_data()` 保持 `0x01` 请求及双臂数据的返回结构。

#### 验证

- S570 模拟链路专项测试及 `common_read_regression_test.py`、`test_utils.py` 共 135 项通过，覆盖默认静默、沿用已有日志配置、收发日志及失败原因、参数校验、导入兼容、新旧版本回包、新指令及双臂数据解析。

### 2026-12-11

#### 新增

#### 变更

#### 修复

- `get_local_language()` 将 Windows 的 `Chinese (Simplified)_China` 语言名称识别为 `zh_CN`，保留中文系统的中文提示。

#### 验证

- 补充 Windows 中文名称、区域差异及环境变量优先级回归测试；`tests/test_utils.py` 与 `tests/common_read_regression_test.py` 共 56 项通过。
- 在中文 Windows / Python 3.12 环境确认原生 `LC_CTYPE` 名称解析为 `zh_CN`；`git diff --check` 通过。

### 2026-12-02

#### 新增

- 新增 `pymycobot.language.get_local_language()`，统一识别支持的中英文语言环境并提供环境变量回退。

#### 变更

- `myagvpro.py`、`pro630.py`、`pro450client.py`、`mercury_api.py`、`ultraarm_p1_base.py` 和 `common.py` 改用统一语言检测逻辑。

#### 修复

- 移除 `locale.getdefaultlocale()`，消除 Python 3.12 的弃用警告，并兼容 Python 3.15 的移除行为。
- 串口写入发生 `SerialException` 时在记录错误后重新抛出，避免通信断开被静默吞掉。

#### 验证

- `tests/test_utils.py` 共 46 项通过，覆盖中文、英文、非支持语言、环境变量回退和默认英文回退。
- `python -W error::DeprecationWarning -c "from pymycobot import MyCobot280"` 通过；相关模块语法编译和 `git diff --check` 通过。
- `tests/common_read_regression_test.py` 覆盖串口写入异常的日志记录和向上抛出行为；与 `tests/test_utils.py` 合计 49 项通过。

### 2026-11-20

#### 新增

- Pro450Client 新增 `set_machine_version()`（`0x38`）和 `get_machine_version()`（`0x39`），用于主控固件 2.0 及以上的结构设置与读取，并补充中英文接口和配置说明。

#### 变更

- Pro450 固件 2.0 及以上按结构版本选择和刷新实例的 J5 软件限位。初始化查询最多尝试三次，无法识别时回退旧结构范围。
- 将 Pro450 结构版本指令码归入 `common.py` 的 `ProtocolCode`，复用通用单字节收包流程和返回值校验。
- `set_machine_version()` 成功切换到不同结构后输出并记录必须重新辨识机器的 warning 日志，重复设置同一结构返回 `0` 时不输出或记录该提示。
- 移除结构版本接口的专用锁，复用 Pro450 既有通信锁完成指令收发。
- 缓存实例初始化时读取的主控版本。主控低于 2.0 或主控版本无法确认时，结构版本接口返回 `-1` 并输出提示，不发送 `0x38`、`0x39`。
- `set_machine_version()` 的结构版本参数校验接入 `error.py` 的 Pro450 统一校验入口。
- 结构版本单字节响应接入 Pro450Client 通用解析分支，结构版本接口调整到类末尾。
- 结构版本公开接口复用既有通信异常行为，初始化期间的结构版本重试继续处理通信异常。

#### 修复

- 重新辨识提示的 warning 日志移除 `⚠️` 符号，避免 GBK 日志处理器发生 `UnicodeEncodeError`；控制台提示保留该符号。

#### 验证

- `tests/test_utils.py` 共 39 项通过，覆盖与实机日志一致的直接单字节应答、固件版本分流、J5 限位、不同结构设置返回 `1` 或 `2`、重复设置返回 `0`、设置回包丢失后的重新读取和失败回退。确认 `pro450_close_loop.py` 无差异。

### 2026-11-19

#### 变更

- 整理 `pro450_close_loop.py` 中 `_mesg` 的 `wait_time` / `timeout` / `big_wait_time` 配置：去掉 `Pro450Client` 类名判断与重复赋值，合并为单层 450 超时表；保留 Mercury 力控/三指夹爪等待及 `B5` 寄存器 `13/36` 长等待，行为不变。
- 更新 Pro450 中英文使用文档：补充运动三档（完全开环 / 第一层闭环 / 完整闭环）、`set_limit_switch(2, state)`、`go_home`，以及 `send_angle(s)` / `send_coord(s)` 的 `_async` 说明。

#### 修复

- 闭环运动等待中，`is_moving()` 返回 `-1`（无回包/通信失败）时不再当作“仍在运动”继续等待；连续三次失败后结束等待并返回 `-1`，避免下电后发运动指令长时间刷 `0x2B`。
- Mercury A1 仅保留 `server_A1_close_loop.py` 作为 Socket 服务端入口，删除旧的 `Server_A1.py` 与 `Server_A1_2.py`，避免误用。
- `server_A1_close_loop.py` 补齐 `GET_LIMIT_SWITCH (0x0F)` 回包转发，避免 `MercurySocket` 初始化查询的串口响应滞留并错位到后续读取接口。
- `server_A1_close_loop.py` 的 `/dev/ttyAMA1` 初始化与 `Mercury` 串口客户端保持一致，在打开端口前设置 `RTS=False`，并使用单一常驻读线程逐字节组装、CRC 校验后转发完整响应帧，避免空包或半帧造成查询和关节角度错位。
- `server_A1_close_loop.py` 在 CRC 校验失败时输出异常帧日志，便于定位协议帧错误。
- 修复 Mercury 力控夹爪零位校准的等待判断：正确识别 `0xD8` 帧中的校准子命令 `0x0D`，最多等待 10 秒获取 `FF 01` 确认，避免串口和 Socket 接口在设备完成校准前提前返回。

#### 验证

- `python -m py_compile pymycobot/pro450_close_loop.py` 通过；对照确认各 genre 的等待参数与重构前一致。
- 对照确认中英文文档三档表与 `set_limit_switch` / `_async` 行为一致。
- `server_A1_close_loop.py` 及 `pymycobot/close_loop.py` 通过语法编译检查。
- 模拟串口分段到达 `0x0F` 与 `0x02` 回包，确认常驻读线程仅转发 CRC 校验通过的完整帧。

### 2026-11-18

#### 修复

- Pro450 闭环等待中，`TOOL_SERIAL_WRITE_DATA`（`0xB5`）超时不再调用手臂 `is_moving`（`0x2B`）判定丢包并重发，避免夹爪校准等透传指令被误重传后返回 `-1`。

#### 验证

- 代码审阅确认仅排除 `TOOL_SERIAL_WRITE_DATA` 的手臂丢包重传分支；手臂运动指令路径未改动。

### 2026-11-12

#### 新增

- Pro450Client 新增 `update_screen_firmware()`，通过 RK 后端 `POST /testtool/firmware` 上传并烧录 450 屏幕固件。

#### 变更

- 屏幕固件只接受 `450_Screen_Vx.y.z.bin` 命名，接口自动解析并提交版本号；文件名、文件存在性及超时参数由 `error.py` 统一校验。
- 新增 `requests` 运行时依赖，并补充 Pro450 中英文接口说明。

#### 修复

#### 验证

- 补充屏幕固件上传请求、非标准文件名和缺失文件拒绝的单元测试。

### 2026-11-04

#### 新增

- Pro450Client 实例化时读取主控 `get_system_version()` 并按版本选择 J5 软件限位：1.4 及以上使用新结构 `-252° ~ 72°`，旧结构保持 `-162° ~ 162°`。

#### 变更

- Pro450 的角度校验、软件限位设置和多关节角度校验改为使用实例缓存的结构配置；系统版本读取最多重试 3 次，失败时回退旧结构配置。
- 更新 Pro450 中英文文档，说明新旧结构 J5 限位和版本识别规则。

#### 验证

- `tests/test_utils.py` 共 27 项测试通过，覆盖 Pro450 新旧结构 J5 边界、版本重试及失败回退；相关模块通过语法编译和 `git diff --check`。

### 2026-10-29

#### 修复

- 修复 P1 M605 读取空 SN 时的解析异常；屏幕固件烧录后返回 `SN:` 将正常返回空字符串 `""`，不再重试或报超时。读取已设置的 SN 也改为保留原始字符串及前导零。

#### 变更

- P1 M604 设置 SN 的格式校验调整为 `ERUAP` 加 11 位数字，共 16 位，例如 `ERUAP12608000001`。
- P1 M604 设置 SN 时自动将小写字母转换为大写后再校验和发送，例如 `eruap12608000001` 会发送为 `ERUAP12608000001`。

#### 验证

- `tests/test_utils.py` 共 23 项测试通过，包含空 SN 响应、M604 SN 格式校验及小写 SN 自动大写的回归测试；`pymycobot/ultraarm_p1_base.py`、`pymycobot/error.py`、`pymycobot/ultraarm_p1_internal.py` 通过语法编译检查。

### 2026-09-28

#### 修复

- `set_zero_calibration()` 发送 M30 后，延后 0.6 秒再开始 M200 运动状态查询，避免固件内部延迟启动期间连续返回 `MainMoving:0` 而被提前判定到位。
- 补充 P1 碰撞错误码 `4` 的 J4 映射；校准时收到 `$CollisionDetectionError:4` 将返回 J4 碰撞及 `collision_unlock()` 解锁提示。

#### 验证

- `tests/test_utils.py` 共 16 项测试通过，包含 M30 校准状态查询延迟和 J4 碰撞错误码的回归测试；`pymycobot/ultraarm_p1_base.py`、`pymycobot/robot_info.py` 通过语法编译检查。

### 2026-09-17

#### 新增

- 新增 ultraArm P1 的运动暂停、运动恢复和关节加速度接口，对应 M6、M7、M8、M9 协议指令。
- 新增 P1 M92 编码器位置更新接口 `update_encoder_data()`，不提供兼容别名。
- 在中英文使用文档中补充新增的 P1 接口说明。
- 新增项目规则，要求 Cursor 和 Codex 会话读取并维护本文档。

#### 变更

- P1 M200 运动到位判断改为连续收到三次停止状态后才确认到位。
- `get_default_sensor_initialize(sensor_type)` 的响应超时时间调整为 500 毫秒，并补充传感器类型 1～7 的说明。

#### 修复

- 修复 P1 M110 对单个及多个浮点传感器数值的解析。
- 修复 RFID 传感器响应解析，例如将 `85 8C D5 AB` 拼接后返回卡号 `858CD5AB`。

#### 验证

- P1 专项单元测试覆盖 M6、M7、M8、M9、M92、M110 传感器解析及 M200 连续三次停止确认。
- `tests/test_utils.py` 共 14 项测试通过；`pymycobot/ultraarm_p1_base.py` 通过语法编译检查。
- 完整测试集仍存在与本次修改无关的收集错误，涉及 `tests/test_generator.py` 和 `tests/test_socket.py`。
