# 项目变更记录

本文档记录后续会话需要了解的开发变更。正式版本发布历史仍记录在 `CHANGELOG.md` 中。

## 未发布

### 2026-12-25

#### 新增

- MyCobot 280 M5 串口和 Socket 新增底座通用 I2C 接口 `get_i2c_data()`、`set_i2c_data()`，协议命令为 `0xC4`。
- 读成功返回 `list`，设备报错时返回错误码 `1/2/3`。写成功返回 `1`，设备报错时返回 `[0, 错误码]`。无回包或回包无效均返回 `-1`。
- `reg=0xFFFF` 表示不写寄存器。该接口主机等待 300 ms，超时不重发。
- 已将实机验证过的底座 I2C 传感器读法合并进 MyCobot 280 中英文 API 文档第 12 节。
- MechArm 270 M5 串口和 Socket 同步新增底座通用 I2C 接口 `get_i2c_data()`、`set_i2c_data()`，协议、返回值和 300 ms 等待与 280 一致。
- 已将同一套传感器读法写入 MechArm 270 中英文 API 文档第 11 节，后面章节编号顺延。

#### 变更

- `get_i2c_data()` 的读取长度参数由 `n` 改为 `data_len`。
- 串口 `GET_SSID_PWD` 读路径补上 `_read` 调试日志，有回包和空包都会输出。
- MyCobot 280 和 MechArm 270 中英文 API 文档补充 `get_basic_io_mode()` 的 `0xFF`（255，未设置）及各引脚的上电默认模式。

#### 修复

- 两款 M5 的串口和 Socket 底座 I2C 读写长度按 `0x01 ~ 0x20` 校验，支持 1～32 字节。串口 `0xC4` 回包的长度字段上限调整为 35，其他命令不变。同步更新中英文文档和接口注释。
- `parse_basic_io_reply()` 要求 A0～A3 回包恰好为 7 字节，长度字段为 `0x04`，不符合时返回 `-1`。
- 280 和 270 的串口及 Socket 写接口 `set_i2c_data()` 保留失败状态字，无从机应答返回 `[0, 1]`，与写成功的 `1` 区分。同步更新中英文文档和接口注释。

#### 验证

- `tests/mycobot280_i2c_test.py` 和 `tests/mycobot280socket_i2c_test.py` 覆盖读写成功、无寄存器访问、16 位寄存器、协议错误码、无回包不重试和非法参数。
- `tests/mecharm270_i2c_test.py` 和 `tests/mecharmsocket_i2c_test.py` 覆盖 270 串口和 Socket 的同类场景。
- 底座 I2C 已在 MyCobot 280 和 MechArm 270 上实机验证 Ultrasonic-I2C、Joystick2、ToF Ranging Unit、RFID2、ENV-IV 和 1-to-3 HUB。
- `tests/common_read_regression_test.py` 覆盖串口 `GET_SSID_PWD` 有回包和空包时的 `_read` 日志与返回值。
- 新增 `tests/basic_i2c_length_test.py` 覆盖长帧读写、越界拦截和回包数据不足。I2C、底座 IO、公共收发与 UNO Q Bridge 离线测试共 111 项通过。
- 离线验证 A0～A3 正常帧、空包、短帧、超长帧、粘包和全部非法长度字段，确认 A3 的 `0xFF` 仍能正常返回。
- 扩展四种连接方式的 I2C 测试，覆盖读写错误码 `1/2/3` 和写入无回包不重试，相关离线测试共 127 项通过。回放已有日志，确认写成功和无从机应答返回不同结果。

### 2026-12-24

#### 新增

- MyCobot 280 串口和 Socket 新增 `get_basic_modify_version()`、`set_basic_io_mode()`、`get_basic_io_mode()`。
- MechArm 270 串口和 Socket 同步新增上述接口。
- 新增 `parse_basic_io_reply()`，统一解析 A0～A3 回包。

#### 变更

- 280 串口、280 Socket、270 串口和 270 Socket 的 A0～A3 成功时返回 `[pin_no, value]`，无回复或回包校验失败时返回 `-1`。
- 280 与 270 底部 IO 按输入、输出和模式分别校验脚号；`35`、`36` 只能作为输入。
- 串口 `_write` 调试日志改为与 `_read` 一致的大写十六进制。
- 包版本更新为 `4.0.9b1+280`。
- 更新 MyCobot 280 与 MechArm 270 中英文 API 文档。UNO Q Bridge 路径仍使用旧的 A0～A3 返回值。

#### 验证

- `tests/mycobot280_basic_io_mode_test.py`、`tests/mycobot280socket_basic_io_test.py`、`tests/mecharm270_basic_io_test.py`、`tests/mecharmsocket_basic_io_test.py` 与 `tests/common_read_regression_test.py` 共 40 项通过。

### 2026-12-22

#### 新增

- Mercury 中英文文档补充 VR 模式和关节模型方向接口。

#### 变更

- 调整 Mercury 中英文 VR 模式及模型方向接口的位置，更新部分中文接口返回值说明。
- 对照 X1/B1 协议及代码补充中英文公开接口，拆分合并接口说明并标注待确认项；排除协议标注的内部接口。
- 将新增及待确认的 Mercury 接口归入对应章节，按代码和协议补充中英文参数、返回值及固件适用性说明。
- 对照 A1、B1 和 X1 协议移除无对应接口及灰色删除项，补充 A1 专有接口范围并更正辨识模式说明。
- 按要求保留 `is_motor_pause()` 的中英文接口说明。
- 修正 Mercury VR 模式和模型方向的代码注释，接口文档直接说明数值含义；命令参数仍按原值发送。
- Mercury 中文文档将关节速度、电流和状态接口拆分说明。

#### 验证

- 对照 A1 和左右臂协议检查接口名称、灰色删除项及内部标记；核查中英文独立接口标题、参数、返回值和差异格式。
- 对照 `close_loop.py` 核查新增接口的签名和参数，执行 `git diff --check`。

### 2026-12-11

#### 新增

#### 变更

#### 修复

- `get_local_language()` 将 Windows 的 `Chinese (Simplified)_China` 语言名称识别为 `zh_CN`，保留中文系统的中文提示。

#### 验证

- 补充 Windows 中文名称、区域差异及环境变量优先级回归测试；`tests/test_utils.py` 与 `tests/common_read_regression_test.py` 共 56 项通过。
- 在中文 Windows / Python 3.12 环境确认原生 `LC_CTYPE` 名称解析为 `zh_CN`；`git diff --check` 通过。


### 2026-12-11

#### 优化

- 完善 Mercury 中英文 F100 力控夹爪及 H100 三指夹爪接口返回值说明，参考 320 文档补充具体含义和无反馈结果。
- 优化 `close_loop.py` 串口收发等待机制：`_mesg` 使用 `threading.Condition` 事件唤醒替代 `time.sleep(0.001)` 轮询，`read_thread` 串口分支改为阻塞 `read(1)` 替代 `inWaiting()` + `time.sleep(0.001)` 轮询，降低 Python 侧通信延迟与抖动。
- 将包版本更新为 `4.0.9b2+abx1`。

#### 修复

- `get_local_language()` 将 Windows 的 `Chinese (Simplified)_China` 语言名称识别为 `zh_CN`，保留中文系统的中文提示（同步 PR #276）。

#### 验证

- 对照 320 中英文夹爪文档检查 Mercury 各接口返回值，`git diff --check` 通过。
- 在 Mercury A1（`/dev/ttyAMA1`）完成 115200 全链路、仅主串口 1M（末端与夹爪 115200）、三端 1M 全链路三档波特率 × `debug=True/False` 共 18 组 1000 次连续读数测试（`get_system_version`、`get_angles`、`get_pro_gripper_angle`），全部 0% 丢包、0% 错误；三端 1M 关闭 `debug` 下读版本平均 3.752 ms、关节角 4.989 ms、夹爪 8.885 ms（约 113 Hz）。

### 2026-12-10

#### 新增

- Mercury 新增主通信串口波特率设置和读取接口，白名单由统一参数校验处理；设置成功后切换本地串口并读取确认，Socket 设置不支持。切换期间不得并发调用同一实例。
- Mercury 中英文 API 文档末尾新增 F100 力控夹爪及 H100 三指夹爪独立章节，按接口列出功能、参数和返回值，并补充常用夹爪寄存器表。
- Mercury 新增 `get_tool_config()`，读取末端 485 波特率和超时时间。
- Mercury 新增 `is_motor_pause()`，读取电机暂停状态。

#### 修复

- 将 `MercurySocket` 的 J12 角度上限从 245° 修正为 220°，与串口接口一致。
- 修复 H100 捏合接口在 `idle_flag=None` 时未传递指定夹爪 ID 的问题；读取全部关节角度时正确传递夹爪 ID。
- Mercury 和 MercurySocket 的 `tool_serial_set_timeout()` 默认 10000 ms，校验 1000～10000 ms 并按高字节在前发送两字节超时值。
- Mercury 和 MercurySocket 的 `tool_serial_set_baud()` 按高字节在前编码四字节波特率，修复大于 255 的波特率无法发送的问题。

#### 变更

- Mercury 通信接口无有效反馈时返回 `-1`，同步更新中英文文档；发送异常及主串口波特率设置确认失败仍按原方式抛出异常。
- `close_loop.py` 的 `SET_FRESH_MODE` 等待回复最长 5 秒，适用于共用该处理逻辑的机型及其子类；移除不适用的 Pro450 判断。
- 将 Mercury 状态说明和日志私有方法移至内部方法区域，不改变接口行为。
- Pro450 调试日志接口说明按协议补充 bit3、bit4、组合值和日志目录，修正 `7` 为全部日志的描述。
- Mercury 的 `get_robot_status()` 对 23 项状态格式输出并记录碰撞、运动、关节限位及中英文电机／通信错误说明，保持原列表返回格式；日志文件由既有日志配置决定。
- Mercury 中英文文档补充 X1 J11 下巴、J12 头颈和 J13 腰部的右臂单关节控制及 SDK 角度范围。
- Mercury 中英文 API 文档补充 B1、X1 双臂固定串口及实例化示例。
- Mercury 和 MercurySocket 设置末端波特率后自动发送 `tool_serial_ready()`（`0xB2`）并返回其结果，包括设置返回失败或超时的情况。
- 将包版本更新为 `4.0.9b1+abx1`。

#### 验证

- Mercury 相关测试共 117 项通过，覆盖无反馈、无效回复、波特率设置及刷新模式超时。
- `tests/mercury_fresh_mode_test.py` 验证串口、Socket 及子类的回复、5 秒超时和不重发行为。
- `tests/mercury_serial_baud_test.py` 覆盖协议帧、参数校验、自动切换、读取确认和失败处理；用户实机日志显示 X1 左臂从 1000000 切换到 115200 并回读成功。
- `tests/mercury_robot_status_test.py` 验证状态私有方法调整后的返回、输出和日志行为。
- 对照协议第一张截图核对 Pro450 debug 日志位定义、组合示例和默认日志说明；`git diff --check` 通过。
- `tests/mercury_robot_status_test.py` 覆盖状态说明、未知错误位、原始返回列表以及日志文件和控制台输出。
- `tests/mercury_joint_limits_test.py` 覆盖 J12 上限及 J11～J13 的单关节校验。
- `tests/mercury_hand_pinch_test.py` 覆盖捏合接口及读取全部关节角度的夹爪 ID 传递。
- 对照 `end_control.py` 核对中英文夹爪文档的方法名和签名，并标注当前 H100 的 ID 传递限制。
- `tests/mercury_tool_config_test.py` 验证查询帧及配置响应解析。
- `tests/mercury_motor_pause_test.py` 验证命令帧和单字节状态解析。
- `tests/mercury_timeout_test.py` 覆盖超时边界、无效参数、协议帧和 CRC。
- `tests/mercury_baud_test.py` 覆盖串口和 Socket 的波特率、初始化命令顺序及 CRC。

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
