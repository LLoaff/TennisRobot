# 网球拾取发射机器人 ROS-MCU 通信协议

版本：V1.1  
适用对象：网球拾取发射一体机器人  
通信方向：ROS -> MCU，MCU -> ROS  
推荐通信方式：UART 二进制协议，后续可迁移到 CAN / RS485  

## 1. 设计目标

本协议用于连接上位机 ROS 系统与下位机 MCU 控制系统。

ROS 侧主要负责：

- 机器人任务状态机
- 激光雷达避障
- 建图与定位
- 网球视觉识别
- 路径规划
- 手机 App / 手柄控制

MCU 侧主要负责：

- 底盘电机闭环控制
- 拾球电机控制
- 发射飞轮控制
- 上球机构控制
- 舵机 / 步进电机控制
- 编码器和传感器采集
- 急停、安全联锁和通信超时保护

设计原则：

- ROS 负责决策，MCU 负责实时控制。
- 协议必须支持模式切换、运动控制、发射控制、状态反馈和故障保护。
- MCU 即使在 ROS 掉线时，也必须能独立停车和保护执行机构。

## 2. 通信方式建议

### 2.1 原型阶段

| 项目 | 建议 |
|---|---|
| 通信方式 | UART |
| 波特率 | 115200 / 460800 / 921600 |
| 数据格式 | 8N1 |
| 校验方式 | CRC16-Modbus |
| ROS 发送周期 | 20-50 ms |
| MCU 状态回传周期 | 20-50 ms |

### 2.2 工程阶段

| 项目 | 建议 |
|---|---|
| 通信方式 | CAN / RS485 |
| CAN 速率 | 500 kbps / 1 Mbps |
| 多节点 | 底盘板、发射板、拾球板、安全板 |
| 安全策略 | 独立急停 + 通信超时保护 |

第一版建议使用 UART 快速调通。若车体电机、电源和发射飞轮干扰较大，建议升级为 CAN 或 RS485。

## 3. 通信帧格式

### 3.1 基础帧结构

```text
帧头 | 协议版本 | 设备ID | 模式ID | 命令ID | 序号 | 长度 | 数据 | CRC16
```

| 字段 | 长度 | 说明 |
|---|---:|---|
| 帧头 | 2 Byte | 固定 `0xAA 0x55` |
| 协议版本 | 1 Byte | 当前版本使用 `0x11`，表示 V1.1 |
| 设备ID | 1 Byte | 目标设备或发送设备 |
| 模式ID | 1 Byte | 当前机器人工作模式 |
| 命令ID | 1 Byte | 控制命令或反馈命令 |
| 序号 | 1 Byte | `0-255` 循环递增，用于丢包检测和 ACK 匹配 |
| 长度 | 1 Byte | 数据区长度，单位 Byte |
| 数据 | N Byte | 命令参数或状态数据 |
| CRC16 | 2 Byte | CRC16-Modbus，低字节在前 |

完整格式：

```text
AA 55 | Ver | Dev | Mode | Cmd | Seq | Len | Data... | CRC_L CRC_H
```

### 3.2 为什么比初版增加版本号和序号

初版字段为：

```text
帧头 | 设备ID | 模式ID | 命令ID | 长度 | 数据 | CRC
```

优化后增加：

- `协议版本`：方便后续升级，不同固件版本也能兼容。
- `序号 Seq`：用于判断重复帧、丢帧，并支持 ACK 应答。
- `ACK / NACK`：关键命令必须确认执行结果，例如急停复位、切换模式、单次上球。

## 4. 数据编码约定

| 类型 | 长度 | 说明 |
|---|---:|---|
| `uint8` | 1 Byte | 无符号 8 位 |
| `int8` | 1 Byte | 有符号 8 位 |
| `uint16` | 2 Byte | 无符号 16 位，小端 |
| `int16` | 2 Byte | 有符号 16 位，小端 |
| `uint32` | 4 Byte | 无符号 32 位，小端 |
| `int32` | 4 Byte | 有符号 32 位，小端 |
| `float32` | 4 Byte | 不建议第一版使用，优先使用整数缩放 |

统一单位：

| 数据 | 单位 |
|---|---|
| 线速度 `vx` | mm/s |
| 横向速度 `vy` | mm/s，差速底盘可固定为 0 |
| 角速度 `wz` | 0.01 rad/s |
| 轮速 | rpm |
| 飞轮转速 | rpm |
| 角度 | 0.1 degree |
| 距离 | mm |
| 电压 | 0.01 V |
| 电流 | 0.01 A |
| 温度 | 0.1 °C |

示例：

```text
vx = 300 mm/s      -> int16 = 300
wz = 0.50 rad/s   -> int16 = 50
pitch = 15.5°      -> int16 = 155
voltage = 24.36 V  -> uint16 = 2436
```

## 5. 设备 ID

| 设备 | Device_ID | 说明 |
|---|---:|---|
| 广播 | `0x00` | 所有设备接收 |
| ROS 主控 | `0x01` | Jetson / Raspberry Pi |
| 底盘 MCU | `0x10` | 底盘电机、编码器 |
| 拾球 MCU | `0x20` | 滚刷、输送、储球检测 |
| 发射 MCU | `0x30` | 飞轮、上球、角度 |
| 安全 MCU | `0x40` | 急停、限位、防护罩 |
| 一体化 MCU | `0x7F` | 一个 STM32 控制全部机构 |

如果第一版只有一个 STM32，推荐使用：

```text
Device_ID = 0x7F
```

## 6. 模式 ID

| 模式 | Mode_ID | 说明 |
|---|---:|---|
| 待机模式 | `0x00` | 电机关闭，等待命令 |
| 遥控模式 | `0x01` | 手柄 / App 直接控制 |
| 拾球模式 | `0x02` | 自动寻找并拾取网球 |
| 避障模式 | `0x03` | 雷达避障 / 局部避障 |
| 发球模式 | `0x04` | 发射机构工作 |
| 建图模式 | `0x05` | ROS SLAM 建图 |
| 加载模式 | `0x06` | 加载已保存地图并定位 |
| 停止模式 | `0x07` | 软件停止所有动作 |
| 急停模式 | `0x08` | 硬件或软件急停 |
| 自检模式 | `0x09` | 上电自检和机构测试 |
| 调试模式 | `0x0A` | 开发调试使用 |

模式切换建议由 ROS 发起，MCU 根据安全条件决定是否允许切换。例如急停未复位时，MCU 应拒绝切换到发球模式。

## 7. 命令 ID 总表

### 7.1 通用命令

| 命令 | Cmd_ID | 方向 | 是否需要 ACK | 数据 |
|---|---:|---|---|---|
| 心跳 | `0x01` | ROS -> MCU | 否 | `seq_echo:uint8` |
| 设置模式 | `0x02` | ROS -> MCU | 是 | `target_mode:uint8` |
| ACK 应答 | `0x03` | 双向 | 否 | `ack_cmd:uint8, ack_seq:uint8, result:uint8` |
| NACK 应答 | `0x04` | 双向 | 否 | `nack_cmd:uint8, nack_seq:uint8, reason:uint8` |
| 请求状态 | `0x05` | ROS -> MCU | 否 | `status_type:uint8` |
| 参数写入 | `0x06` | ROS -> MCU | 是 | `param_id:uint16, value:int32` |
| 参数读取 | `0x07` | ROS -> MCU | 是 | `param_id:uint16` |
| 参数反馈 | `0x08` | MCU -> ROS | 否 | `param_id:uint16, value:int32` |

ACK `result` 建议：

| result | 含义 |
|---:|---|
| `0x00` | 成功 |
| `0x01` | 已接收，正在执行 |
| `0x02` | 已完成 |

NACK `reason` 建议：

| reason | 含义 |
|---:|---|
| `0x01` | CRC 错误 |
| `0x02` | 长度错误 |
| `0x03` | 命令不支持 |
| `0x04` | 当前模式不允许 |
| `0x05` | 安全条件不满足 |
| `0x06` | 参数超限 |
| `0x07` | 执行器忙 |

### 7.2 ROS -> MCU 控制命令

| 命令 | Cmd_ID | 数据内容 |
|---|---:|---|
| 设置底盘速度 | `0x10` | `vx:int16, vy:int16, wz:int16` |
| 设置底盘轮速 | `0x11` | `left_rpm:int16, right_rpm:int16` |
| 底盘刹车 | `0x12` | `brake_enable:uint8` |
| 设置拾球电机速度 | `0x20` | `collector_rpm:int16, conveyor_rpm:int16, enable:uint8` |
| 拾球机构反转 | `0x21` | `reverse_ms:uint16` |
| 设置发射电机速度 | `0x30` | `upper_rpm:uint16, lower_rpm:uint16, enable:uint8` |
| 设置发射角度 | `0x31` | `yaw:int16, pitch:int16` |
| 单次上球 | `0x32` | `feed_once:uint8` |
| 连续上球 | `0x33` | `interval_ms:uint16, count:uint8` |
| 停止上球 | `0x34` | `stop_feed:uint8` |
| 停止全部执行器 | `0x40` | `stop_level:uint8` |
| 软件急停 | `0x41` | `estop_enable:uint8` |
| 急停复位 | `0x42` | `reset_key:uint16` |
| 蜂鸣器 / 指示灯 | `0x43` | `buzzer:uint8, led:uint8` |

### 7.3 MCU -> ROS 状态反馈命令

| 命令 | Cmd_ID | 数据内容 |
|---|---:|---|
| 心跳响应 | `0x81` | `seq_echo:uint8, mcu_state:uint8` |
| 当前模式反馈 | `0x82` | `current_mode:uint8, allowed_mode_mask:uint16` |
| 底盘状态 | `0x90` | `vx:int16, vy:int16, wz:int16, left_rpm:int16, right_rpm:int16` |
| 拾球状态 | `0xA0` | `collector_rpm:int16, conveyor_rpm:int16, ball_detected:uint8, ball_count:uint8, jam:uint8` |
| 发射状态 | `0xB0` | `upper_rpm:uint16, lower_rpm:uint16, ready:uint8, ball_loaded:uint8` |
| 角度状态 | `0xB1` | `yaw:int16, pitch:int16, limit_state:uint8` |
| 电源状态 | `0xC0` | `voltage:uint16, current:int16, battery_percent:uint8, temperature:int16` |
| 安全状态 | `0xD0` | `estop:uint8, cover:uint8, obstacle:uint8, limit:uint8, fault_code:uint16` |
| 错误反馈 | `0xE0` | `error_code:uint16, error_level:uint8, error_source:uint8` |
| 参数反馈 | `0xE1` | `param_id:uint16, value:int32` |

## 8. 数据区详细定义

### 8.1 设置底盘速度 `0x10`

方向：ROS -> MCU  
是否需要 ACK：否，周期性命令  

| Byte | 字段 | 类型 | 单位 |
|---:|---|---|---|
| 0-1 | `vx` | int16 | mm/s |
| 2-3 | `vy` | int16 | mm/s |
| 4-5 | `wz` | int16 | 0.01 rad/s |

差速底盘中，`vy` 固定为 0。

示例：

```text
vx = 300 mm/s
vy = 0 mm/s
wz = 0.50 rad/s

Data = 2C 01 00 00 32 00
```

### 8.2 设置拾球电机速度 `0x20`

方向：ROS -> MCU  
是否需要 ACK：可选  

| Byte | 字段 | 类型 | 单位 |
|---:|---|---|---|
| 0-1 | `collector_rpm` | int16 | rpm |
| 2-3 | `conveyor_rpm` | int16 | rpm |
| 4 | `enable` | uint8 | 0 关闭，1 开启 |

### 8.3 设置发射电机速度 `0x30`

方向：ROS -> MCU  
是否需要 ACK：是  

| Byte | 字段 | 类型 | 单位 |
|---:|---|---|---|
| 0-1 | `upper_rpm` | uint16 | rpm |
| 2-3 | `lower_rpm` | uint16 | rpm |
| 4 | `enable` | uint8 | 0 关闭，1 开启 |

示例：

```text
上飞轮 = 4500 rpm
下飞轮 = 5200 rpm
enable = 1

Data = 94 11 50 14 01
```

### 8.4 设置发射角度 `0x31`

方向：ROS -> MCU  
是否需要 ACK：是  

| Byte | 字段 | 类型 | 单位 |
|---:|---|---|---|
| 0-1 | `yaw` | int16 | 0.1 degree |
| 2-3 | `pitch` | int16 | 0.1 degree |

示例：

```text
yaw = -10.0°
pitch = 15.5°

Data = 9C FF 9B 00
```

### 8.5 单次上球 `0x32`

方向：ROS -> MCU  
是否需要 ACK：是  

| Byte | 字段 | 类型 | 说明 |
|---:|---|---|---|
| 0 | `feed_once` | uint8 | 固定为 1 |

MCU 收到后执行一次上球动作，并通过 ACK 返回“已接收”。动作完成后通过发射状态 `0xB0` 或 ACK result `0x02` 表示完成。

### 8.6 停止全部执行器 `0x40`

方向：ROS -> MCU  
是否需要 ACK：是  

| Byte | 字段 | 类型 | 说明 |
|---:|---|---|---|
| 0 | `stop_level` | uint8 | 停止等级 |

停止等级：

| stop_level | 含义 |
|---:|---|
| `0x01` | 停底盘 |
| `0x02` | 停拾球 |
| `0x03` | 停发射 |
| `0x04` | 停上球 |
| `0xFF` | 停止全部执行器 |

## 9. ROS 话题映射

| ROS Topic / Service | 协议命令 | 说明 |
|---|---|---|
| `/cmd_vel` | `0x10 设置底盘速度` | geometry_msgs/Twist |
| `/robot/mode_cmd` | `0x02 设置模式` | 设置工作模式 |
| `/robot/mode_state` | `0x82 当前模式反馈` | 当前模式和允许切换模式 |
| `/collector/cmd` | `0x20 设置拾球电机速度` | 拾球滚刷和输送 |
| `/collector/reverse` | `0x21 拾球机构反转` | 处理卡球 |
| `/launcher/wheel_cmd` | `0x30 设置发射电机速度` | 双飞轮转速 |
| `/launcher/angle_cmd` | `0x31 设置发射角度` | 云台角度 |
| `/launcher/feed_once` | `0x32 单次上球` | 发射一颗球 |
| `/launcher/feed_auto` | `0x33 连续上球` | 连续训练模式 |
| `/robot/stop` | `0x40 停止全部执行器` | 软件停止 |
| `/robot/estop` | `0x41 软件急停` | 软件急停 |
| `/robot/status` | `0x90/0xA0/0xB0/0xC0/0xD0` | 综合状态 |
| `/robot/fault` | `0xE0 错误反馈` | 故障码 |
| `/battery_state` | `0xC0 电源状态` | 电池状态 |

## 10. 模式与命令权限

| 模式 | 允许命令 |
|---|---|
| 待机模式 | 心跳、设置模式、请求状态、参数读写、自检 |
| 遥控模式 | 底盘速度、拾球控制、发射角度、停止 |
| 拾球模式 | 底盘速度、拾球控制、拾球反转、停止 |
| 避障模式 | 底盘速度、刹车、停止 |
| 发球模式 | 发射电机速度、发射角度、上球、停止 |
| 建图模式 | 底盘速度、停止、状态反馈 |
| 加载模式 | 底盘速度、停止、状态反馈 |
| 停止模式 | 设置模式、请求状态、急停复位 |
| 急停模式 | 心跳、请求状态、急停复位 |
| 自检模式 | 参数读写、机构测试、请求状态 |
| 调试模式 | 全部非急停命令，需限速 |

MCU 应进行权限判断。当当前模式不允许执行某条命令时，返回 NACK：

```text
reason = 0x04 当前模式不允许
```

## 11. 心跳与超时保护

### 11.1 心跳机制

ROS 每 `50 ms` 发送一次心跳：

```text
Cmd_ID = 0x01
Data = seq_echo:uint8
```

MCU 每收到一次心跳后更新通信时间戳，并可返回：

```text
Cmd_ID = 0x81
Data = seq_echo:uint8, mcu_state:uint8
```

### 11.2 超时策略

| 条件 | MCU 动作 |
|---|---|
| 300 ms 未收到 ROS 心跳 | 底盘速度置 0 |
| 500 ms 未收到 ROS 心跳 | 停止拾球电机和输送电机 |
| 1000 ms 未收到 ROS 心跳 | 发射飞轮减速停机 |
| 任何时刻急停触发 | 立即关闭危险执行器 |

### 11.3 安全优先级

```text
硬件急停 > 防护罩/限位 > 通信超时 > 软件急停 > 软件停止 > 普通控制命令
```

## 12. 状态反馈周期

建议状态反馈拆开，不要所有状态塞进一个大包。

| 状态 | Cmd_ID | 推荐周期 |
|---|---:|---:|
| 底盘状态 | `0x90` | 20 ms |
| 拾球状态 | `0xA0` | 50 ms |
| 发射状态 | `0xB0` | 50 ms |
| 角度状态 | `0xB1` | 50 ms |
| 电源状态 | `0xC0` | 200 ms |
| 安全状态 | `0xD0` | 20 ms |
| 错误反馈 | `0xE0` | 事件触发 |

## 13. 错误码设计

| 错误 | Error_Code | 等级 |
|---|---:|---|
| 无错误 | `0x0000` | 0 |
| CRC 校验失败 | `0x0001` | 1 |
| 帧头错误 | `0x0002` | 1 |
| 长度错误 | `0x0003` | 1 |
| 命令不支持 | `0x0004` | 1 |
| 当前模式不允许 | `0x0005` | 1 |
| 通信超时 | `0x0006` | 2 |
| 参数超限 | `0x0007` | 1 |
| 底盘电机过流 | `0x0101` | 2 |
| 底盘编码器异常 | `0x0102` | 2 |
| 拾球机构堵转 | `0x0201` | 2 |
| 上球卡球 | `0x0202` | 2 |
| 储球仓满 | `0x0203` | 1 |
| 发射电机过流 | `0x0301` | 3 |
| 飞轮未达目标转速 | `0x0302` | 2 |
| 发射角度限位触发 | `0x0303` | 2 |
| 急停触发 | `0x0401` | 3 |
| 防护罩打开 | `0x0402` | 3 |
| 电池低压 | `0x0501` | 2 |
| 电源过流 | `0x0502` | 3 |
| MCU 温度过高 | `0x0503` | 2 |

错误等级建议：

| 等级 | 含义 | 处理方式 |
|---:|---|---|
| 0 | 正常 | 无需处理 |
| 1 | 提示 | ROS 记录日志 |
| 2 | 警告 | 限速或停止相关机构 |
| 3 | 严重 | 立即停止危险执行器 |

## 14. CRC16-Modbus

CRC 计算范围：

```text
从协议版本 Ver 开始，到 Data 最后一个字节结束
不包含帧头 AA 55
不包含 CRC 本身
```

即：

```text
CRC = CRC16(Ver + Dev + Mode + Cmd + Seq + Len + Data)
```

CRC 结果低字节在前：

```text
CRC_L CRC_H
```

## 15. 示例帧

### 15.1 ROS 设置底盘速度

参数：

```text
Device_ID = 0x7F
Mode_ID = 0x01 遥控模式
Cmd_ID = 0x10 设置底盘速度
Seq = 0x22
vx = 300 mm/s
vy = 0 mm/s
wz = 0.50 rad/s
```

数据：

```text
Data = 2C 01 00 00 32 00
Len = 06
```

未填 CRC 前的帧：

```text
AA 55 11 7F 01 10 22 06 2C 01 00 00 32 00 CRC_L CRC_H
```

### 15.2 ROS 设置发射飞轮速度

参数：

```text
Device_ID = 0x7F
Mode_ID = 0x04 发球模式
Cmd_ID = 0x30 设置发射电机速度
Seq = 0x23
upper_rpm = 4500
lower_rpm = 5200
enable = 1
```

数据：

```text
Data = 94 11 50 14 01
Len = 05
```

未填 CRC 前的帧：

```text
AA 55 11 7F 04 30 23 05 94 11 50 14 01 CRC_L CRC_H
```

### 15.3 MCU 返回安全状态

参数：

```text
Device_ID = 0x7F
Mode_ID = 0x04 发球模式
Cmd_ID = 0xD0 安全状态
Seq = 0x23
estop = 0
cover = 1
obstacle = 0
limit = 0
fault_code = 0
```

数据：

```text
Data = 00 01 00 00 00 00
Len = 06
```

未填 CRC 前的帧：

```text
AA 55 11 7F 04 D0 23 06 00 01 00 00 00 00 CRC_L CRC_H
```

## 16. MCU 解析流程

推荐 MCU 使用状态机解析串口数据：

```text
等待帧头 AA
  ↓
等待帧头 55
  ↓
读取 Ver
  ↓
读取 Dev / Mode / Cmd / Seq / Len
  ↓
读取 Data
  ↓
读取 CRC
  ↓
校验 CRC
  ↓
检查设备 ID
  ↓
检查模式权限
  ↓
检查参数范围
  ↓
执行命令或返回 NACK
```

关键点：

- 任何状态下遇到新的 `0xAA` 可以重新尝试同步。
- `Len` 必须限制最大值，建议第一版最大 `64 Byte`。
- CRC 错误的帧直接丢弃，必要时统计错误计数。
- 关键命令必须用 ACK / NACK 确认。
- 周期性速度命令不建议每帧 ACK，避免占用带宽。

## 17. ROS 侧节点建议

建议在 ROS 侧单独写一个 `mcu_bridge` 节点。

```text
mcu_bridge
  ├── 订阅 /cmd_vel
  ├── 订阅 /robot/mode_cmd
  ├── 订阅 /collector/cmd
  ├── 订阅 /launcher/wheel_cmd
  ├── 订阅 /launcher/angle_cmd
  ├── 订阅 /launcher/feed_once
  ├── 发布 /robot/status
  ├── 发布 /robot/fault
  ├── 发布 /battery_state
  └── 串口收发 ROS-MCU 二进制协议
```

`mcu_bridge` 内部建议包含：

- 串口接收线程
- 帧解析器
- 命令打包器
- 心跳定时器
- 状态发布器
- ACK 等待队列
- 超时重发机制

## 18. 建议实现顺序

第一阶段先实现最小闭环：

```text
心跳 0x01 / 0x81
设置模式 0x02
底盘速度 0x10
底盘状态 0x90
安全状态 0xD0
停止全部执行器 0x40
```

第二阶段加入拾球和发射：

```text
拾球电机 0x20
拾球状态 0xA0
发射飞轮 0x30
发射角度 0x31
单次上球 0x32
发射状态 0xB0
```

第三阶段加入工程化能力：

```text
参数读写
故障码
ACK / NACK
超时重发
模式权限判断
CAN / RS485 迁移
```

## 19. 推荐最终配置

第一版推荐配置：

```text
通信方式：UART
波特率：921600
帧头：AA 55
协议版本：0x11
最大数据长度：64 Byte
校验：CRC16-Modbus
字节序：小端
ROS 心跳周期：50 ms
MCU 状态回传周期：20-50 ms
通信超时停车：300 ms
```

该协议能够覆盖：

- 遥控模式
- 拾球模式
- 避障模式
- 发球模式
- 建图模式
- 加载定位模式
- 停止模式
- 急停模式
- 自检和调试模式

后续如果升级为 CAN，总体字段可以继续复用，只需要把 `Device_ID + Mode_ID + Cmd_ID` 映射到 CAN ID，并把大数据包拆分成多个 CAN 帧。

