# myAgv

适用于 myAGV Pi 2023 和 myAGV JN 2023。示例中的 `agv` 为已连接的 `MyAgv` 实例。

<details>
<summary>API 目录</summary>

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

设置 LED 颜色和闪烁方式。要显示自定义颜色，先调用 `set_led_mode(1)`。

- `mode`（`int`）为 `1` 时常亮，为 `2` 时闪烁。
- `r`、`g`、`b` 分别为红、绿、蓝通道的强度，均为 0 至 255 的整数。

- **返回值** `None`。发送指令后不等待回包。

## set_led_mode(mode)

选择 LED 显示模式。`mode`（`int`）为 `0` 时显示电量（默认），为 `1` 时显示自定义颜色。掉电后恢复默认模式。

- **返回值** `None`。发送指令后不等待回包。

## get_firmware_version()

读取固件版本号。

- **返回值** 固件版本号（`float`），例如原始值 `12` 对应 `1.2`。未收到有效数据时返回 `None`。

## set_gyro_state(state=1)

设置陀螺仪校准开关。`state`（`int`）为 `1` 时开启（默认），为 `0` 时关闭。掉电后保留此设置。

- **返回值** `None`。发送指令后不等待回包。

## get_gyro_state()

查询陀螺仪校准开关状态。

- **返回值** `1` 表示开启，`0` 表示关闭。未收到有效数据时返回 `None`。

## set_auto_report_state(state)

设置 MCU 数据自动上报。`state`（`int`）为 `1` 时开启，为 `0` 时关闭。V1.2 固件默认关闭自动上报。

- **返回值** `None`。发送指令后不等待回包。

## get_auto_report_state()

查询 MCU 数据自动上报状态。

- **返回值** `1` 表示开启，`0` 表示关闭。未收到有效数据时返回 `None`。

## get_mcu_info()

等待并读取一帧 MCU 主动上报的数据。V1.2 固件上请先调用 `set_auto_report_state(1)` 开启上报。

- **返回值** V1.0 的 29 字节帧解析为 16 项列表，V1.1 及以上的 45 字节扩展帧解析为 29 项列表。未收到有效数据时返回 `None`。

以下索引从 0 开始。索引 16 至 28 仅适用于扩展帧。

| 列表索引 | 含义 |
|---|---|
| 0–2 | 前后、左右和旋转速度的原始值 |
| 3–5 | 三轴加速度（ax、ay、az） |
| 6–8 | 三轴角速度（wx、wy、wz） |
| 9 | 电池状态位字符串，见下表 |
| 10–11 | 电池 1、2 的电压（V） |
| 12–15 | 电机 1 至 4 的电流读数 |
| 16–18 | 横滚角、俯仰角、偏航角 |
| 19 | 电池状态，`0` 正常，`1` 异常 |
| 20 | MPU 状态，`0` 正常，`1` 异常 |
| 21–24 | 电机 1 至 4 的堵转状态，`0` 正常，`1` 堵转 |
| 25–28 | 编码器 1 至 4 的状态，`0` 正常，`1` 异常 |

> 注意：当前 Python 库将姿态角原始值除以 1000，协议标注为除以 100。两者相差 10 倍，使用索引 16 至 18 前请先核实固件的换算比例。

`data[9]` 的低 6 位从左到右依次为 bit5 至 bit0。`1` 表示下表所述状态成立，`0` 表示相应设备未接入或指示灯未亮。

| 位 | 值为 `1` 时的含义 |
|---|---|
| bit5 | 电池 2 已插入 |
| bit4 | 电池 1 已插入 |
| bit3 | 电源适配器已接入 |
| bit2 | 充电桩已接入 |
| bit1 | 电池 2 充电灯亮 |
| bit0 | 电池 1 充电灯亮 |

```python
agv.set_auto_report_state(1)
data = agv.get_mcu_info()
if data is not None:
    battery_status, voltage_1, voltage_2 = data[9:12]
    motor_currents = data[12:16]
```

## go_ahead(speed, timeout=5)

前进。

- `speed`（`int`）为速度设定值，范围为 1 至 127，数值越大速度越快。
- `timeout` 为运动持续时间，单位为秒，默认 5 秒。到时自动调用 `stop()`。

- **返回值** `None`。调用会阻塞到运动控制循环结束。

## retreat(speed, timeout=5)

后退。

- `speed`（`int`）为速度设定值，范围为 1 至 127，数值越大速度越快。
- `timeout` 为运动持续时间，单位为秒，默认 5 秒。到时自动调用 `stop()`。

- **返回值** `None`。调用会阻塞到运动控制循环结束。

## pan_left(speed, timeout=5)

向左平移。

- `speed`（`int`）为速度设定值，范围为 1 至 127，数值越大速度越快。
- `timeout` 为运动持续时间，单位为秒，默认 5 秒。到时自动调用 `stop()`。

- **返回值** `None`。调用会阻塞到运动控制循环结束。

## pan_right(speed, timeout=5)

向右平移。

- `speed`（`int`）为速度设定值，范围为 1 至 127，数值越大速度越快。
- `timeout` 为运动持续时间，单位为秒，默认 5 秒。到时自动调用 `stop()`。

- **返回值** `None`。调用会阻塞到运动控制循环结束。

## clockwise_rotation(speed, timeout=5)

顺时针旋转。

- `speed`（`int`）为速度设定值，范围为 1 至 127，数值越大速度越快。
- `timeout` 为运动持续时间，单位为秒，默认 5 秒。到时自动调用 `stop()`。

- **返回值** `None`。调用会阻塞到运动控制循环结束。

## counterclockwise_rotation(speed, timeout=5)

逆时针旋转。

- `speed`（`int`）为速度设定值，范围为 1 至 127，数值越大速度越快。
- `timeout` 为运动持续时间，单位为秒，默认 5 秒。到时自动调用 `stop()`。

- **返回值** `None`。调用会阻塞到运动控制循环结束。

## stop()

发送停止指令并结束当前运动控制循环。

- **返回值** `None`。发送指令后不等待回包。

## restore()

发送电机堵转恢复指令。

- **返回值** `None`。发送指令后不等待回包。
