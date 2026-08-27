# 网球拾取机器人底盘固件交接文档

本文档面向后续接手嵌入式代码的开发人员，重点说明当前代码结构、硬件映射、通信协议、调试入口，以及后续修改结构、硬件、通信协议时需要同步调整的位置。

当前工程已经适配“两驱差速底盘 + 前/后万向支撑轮 + 前方两个收球电机”的结构。两个后轮为带 AB 相增量编码器的 JGB37-520 直流减速电机，两个前方收球电机为 4820 无刷电机，ROS 上层板通过驱动板 Type-C 对应的 UART4 与 STM32 通信。

## 1. 当前代码总览

主要任务入口在 `Src/freertos.c`：

| FreeRTOS 任务 | 函数 | 作用 |
| --- | --- | --- |
| `chassisTask` | `chassis_task()` | 底盘控制主任务，处理 PS2 输入后的差速映射、收球控制、VOFA 输出；ROS 轮速目标由 `ros_comm_task()` 直接写入 PID 目标 |
| `roscommTask` | `ros_comm_task()` | UART4 与 ROS 上层板通信，接收控制帧并周期回传状态帧 |
| `remoteTask` | `remote_task()` | 遥控相关历史任务，当前底盘主控制逻辑主要在 `chassis_task()` |
| `defaultTask` | `StartDefaultTask()` | 默认空任务 |

核心源码分工如下：

| 文件 | 作用 |
| --- | --- |
| `app/chassis_task.c/.h` | 底盘控制主流程、PS2 摇杆到差速速度映射、ROS/PS2 控制源选择、收球电机挡位接口、PID 参数宏 |
| `app/chassis_mode.h` | 底盘结构体、电机索引、当前两驱差速电机数量定义 |
| `app/ros_comm_task.c/.h` | ROS 串口协议收发、UART4 DMA + IDLE 接收、UART4 DMA 回传、左右轮目标写入 |
| `bsp/motor.c/.h` | TB6612 后轮电机 PWM/方向控制、4820 收球电机 PWM 控制、电机/轮子/编码器换算参数 |
| `bsp/encoder.c/.h` | TIM1/TIM3 编码器测速、TIM6 周期 PID 计算、左右轮实际速度和里程计反解 |
| `bsp/ps2_usart5.c/.h` | PS2 手柄 UART5 文本帧接收和解析 |
| `com/vofa.c/.h` | VOFA FireWater 文本波形输出 |
| `Src/tim.c` | CubeMX 生成的 TIM 初始化，包含编码器、PWM、TIM6 周期中断 |
| `Src/usart.c` | CubeMX 生成的 UART 初始化，包含 UART4/ UART5/ USART2 |
| `Src/stm32f1xx_it.c` | UART4/UART5/TIM 等中断入口 |

## 2. 当前硬件映射

### 2.1 后轮差速电机

| 位置 | 编码器 | 电机驱动 | PWM | 方向 IO | 代码索引 |
| --- | --- | --- | --- | --- | --- |
| 左后轮 | TIM1，PA8=CH1，PA9=CH2 | TB6612_2_B | TIM2_CH3，PB10 | PC8/PC9 | `MOTOR_LEFT_REAR` |
| 右后轮 | TIM3，PB4=CH1，PB5=CH2 | TB6612_1_A | TIM2_CH1，PA15 | PC14/PC13 | `MOTOR_RIGHT_REAR` |

相关代码位置：

- `bsp/motor.c`：`motor_init()` 启动 TIM2 PWM，`motor_control()` 设置 TB6612 方向和占空比。
- `bsp/encoder.c`：`encoder_start()` 启动 TIM1/TIM3 编码器和 TIM6 中断，`update_motor_pid()` 读取编码器并计算 PID。
- `bsp/motor.h`：电机线数、减速比、轮径、最大速度、PWM 上限、电机方向符号。
- `bsp/encoder.h`：编码器方向符号、实际速度限幅、右后轮单相兼容开关。

### 2.2 收球电机

| 位置 | 电机 | PWM | 控制方式 | 代码索引 |
| --- | --- | --- | --- | --- |
| 左前收球 | 4820 无刷 | TIM5_CH1，PA0 | 低有效 PWM，开环 | `MOTOR_LEFT_FRONT_COLLECTOR` |
| 右前收球 | 4820 无刷 | TIM5_CH2，PA1 | 低有效 PWM，开环 | `MOTOR_RIGHT_FRONT_COLLECTOR` |

收球电机当前不接 FG 反馈，不做 PID。挡位对应：

| 挡位 | PWM |
| --- | --- |
| 0 / 关闭 | 0 |
| 1 / 低速 | 30 |
| 2 / 中速 | 60 |
| 3 / 高速 | 90 |

相关代码位置：

- `app/chassis_task.c`：`collector_set_pwm()`、`collector_set_speed()`、`collector_stop()`。
- `app/ros_comm_task.c`：`ros_set_collector_level()` 将 ROS 挡位转为 PWM。
- `bsp/motor.c`：`collector_pwm_set()` 实际写 TIM5 compare。
- `Src/tim.c`：TIM5 配置为 PWM，`OCPolarity = TIM_OCPOLARITY_LOW`。

### 2.3 通信接口

| 用途 | 外设 | 引脚 | 波特率 | 代码 |
| --- | --- | --- | --- | --- |
| ROS 上层板通信 | UART4 | PC10=TX，PC11=RX | 921600 | `app/ros_comm_task.c`、`Src/usart.c` |
| PS2 手柄接收 | UART5 | PC12=TX，PD2=RX | 57600 | `bsp/ps2_usart5.c`、`Src/usart.c` |
| VOFA 调试输出 | USART2 | PA2=TX，PA3=RX | 115200 | `com/vofa.c`、`Src/usart.c` |

## 3. 控制流程

### 3.1 底盘主流程

`chassis_task()` 的周期约为 10 ms，主要流程：

1. `chassis_init()` 初始化 UART5 接收、后轮 PWM、收球 PWM、编码器、PID。
2. 如果收到 PS2 文本帧，调用 `ps2_parse_data()` 解析摇杆和按键。
3. 根据 `chassis_control_source` 判断当前由 PS2 还是 ROS 控制。
4. PS2 控制源下，`data_parsing_speed()` 根据摇杆计算左右轮目标，再写入底盘速度结构。
5. ROS 控制源下，`chassis_task()` 基本不再做 `vx/vz` 分解；UART4 收到的左右轮目标由 `ros_comm_task()` 直接写入 `chassis.motor1_pid[].target`。
6. TIM6 中断中读取编码器、计算 PID、写 TB6612 PWM。
7. 每 50 ms 可通过 VOFA 输出调试波形。

当前实际默认控制源在 `app/chassis_task.c`：

```c
volatile chassis_control_source_t chassis_control_source = CHASSIS_CONTROL_SOURCE_ROS;
```

`app/chassis_task.h` 里仍有一个历史默认宏：

```c
#define CHASSIS_DEFAULT_CONTROL_SOURCE  CHASSIS_CONTROL_SOURCE_PS2
```

但当前源码没有用这个宏初始化 `chassis_control_source`。如果后续要改默认控制源，应直接检查 `app/chassis_task.c` 的全局变量初始化，或者把初始化逻辑改成真正使用该宏。


### 3.2 两轮差速运动学

底盘线速度和角速度定义：

- `chassis.vx`：前进方向速度，单位 m/s。
- `chassis.vy`：横向速度，两轮差速底盘无横移能力，固定为 0。
- `chassis.vz`：绕 z 轴角速度，单位 rad/s。

差速分解在 `app/chassis_task.c` 的 `decompose_and_normalize()`：

```c
left_speed  = vx - vz * DIFF_WHEEL_TRACK / 2
right_speed = vx + vz * DIFF_WHEEL_TRACK / 2
```

如果任一侧轮速超过 `MAX_WHEEL_SPEED`，代码会按比例缩放左右轮速度，保持转向比例。

里程计反解在 `bsp/encoder.c` 的 TIM6 中断：

```c
cur_vx = (left_speed + right_speed) / 2
cur_vz = (right_speed - left_speed) / DIFF_WHEEL_TRACK
```

## 4. 后续如果需要更改结构，需要调整什么？

结构变化指轮距、轮径、电机数量、底盘形式、收球机构尺寸或运动学模型变化。

### 4.1 更改左右轮距

修改位置：

- `app/chassis_task.h`

```c
#define DIFF_WHEEL_TRACK  0.190f
```

说明：

- 单位为 m，当前 0.190 表示左右后轮中心距 190 mm。
- 该值同时影响 ROS 角速度到左右轮速度的分解，以及编码器反馈后的 `cur_vz` 反解。
- 修改后必须实测左转/右转角速度是否符合上层 ROS 预期。

### 4.2 更改轮径

修改位置：

- `bsp/motor.h`

```c
#define WHEEL_DIAMETER  0.095f
```

说明：

- 单位为 m，当前轮径 95 mm。
- 该值影响编码器脉冲到 m/s 的换算，也影响 `MOTOR_MAX_LINEAR_SPEED`。
- 更换轮胎、包胶、外径变化后需要重新测量。

### 4.3 更换后轮电机或减速比

修改位置：

- `bsp/motor.h`

```c
#define ENC_LINE          11.0f
#define ENC_MULTIPLE      4.0f
#define GEAR_RATIO        90.0f
#define MOTOR_OUTPUT_RPM  111.0f
```

说明：

- `ENC_LINE` 是电机转子编码器线数。
- `ENC_MULTIPLE` 当前为 AB 相 4 倍频。
- `GEAR_RATIO` 是减速箱减速比。
- `MOTOR_OUTPUT_RPM` 是输出轴空载转速，用于计算理论最大线速度。
- 更换电机后需要重新整定 `CHASSIS_SPEED_PID_KP/KI/KD`。

### 4.4 更改底盘运动学结构

如果仍然是两轮差速，只需要重点检查：

- `app/chassis_task.c`：`decompose_and_normalize()`。
- `bsp/encoder.c`：TIM6 中断里的 `cur_vx/cur_vz` 反解。
- `app/chassis_task.c`：`set_chassis_speed_from_wheels()`。

如果改为四轮差速、麦克纳姆、舵轮等结构，需要系统性修改：

- `app/chassis_mode.h`：电机数量、`motor_index_t`、`CHASSIS_DRIVE_MOTOR_COUNT`、`CHASSIS_PID_MOTOR_COUNT`。
- `app/chassis_task.c`：运动学分解函数。
- `bsp/encoder.c`：编码器数量、PID 更新数量、里程计反解。
- `bsp/motor.c`：新增电机的 PWM 和方向控制。
- `Src/tim.c` / CubeMX：新增或重分配 PWM、编码器、定时器。
- `com/vofa.c`：根据新电机数量调整调试通道。

### 4.5 更改 PS2 转向手感

当前 PS2 左摇杆策略：

- 左摇杆 Y 控制前进/后退。
- 左摇杆 X 控制转向。
- 纯横向打满时，不让内侧轮停止或反转，而是让内侧轮保持最低前进速度。

修改位置：

- `app/chassis_task.h`

```c
#define CHASSIS_TURN_INNER_MIN_SPEED  0.75 * MOTOR_MAX_LINEAR_SPEED
#define CHASSIS_STICK_DEADBAND        0.03f
```

- `app/chassis_task.c`

```c
static void data_parsing_speed(PS2_HandleTypeDef* ps2)
```

说明：

- 若希望“原地旋转”，需要改 `data_parsing_speed()` 内侧轮策略。
- 若希望转向更灵敏，调小死区或改变 `turn_abs` 到内外轮速度的映射。
- 当前代码里 `CHASSIS_TURN_INNER_MIN_SPEED` 是按比例定义，不是固定 0.05 m/s；如果机械上要求固定最低速度，需要同步修改该宏。

## 5. 后续如果需要更改硬件，需要调整什么？

硬件变化包括电机驱动芯片、PWM 引脚、编码器引脚、串口、收球电机、供电方式等变化。

### 5.1 更改后轮 PWM 或 TB6612 方向引脚

修改位置：

- `bsp/motor.c`
- `Src/tim.c` 或 CubeMX
- `Inc/tim.h`

重点函数：

```c
void motor_init(void)
void motor_control(Chassis_TypeDef* chassis)
```

当前映射：

- 右后轮 PWM：TIM2_CH1。
- 左后轮 PWM：TIM2_CH3。
- 左后轮方向：PC8/PC9。
- 右后轮方向：PC14/PC13。
- TB6612 STBY/使能：PB14、PC15。

注意事项：

- 如果只改 CubeMX 引脚，不改 `motor_control()` 中 GPIO 和 TIM 通道，电机不会按预期动作。
- 如果电机方向反了，优先调整 `bsp/motor.h` 中的 `LEFT_REAR_MOTOR_SIGN` / `RIGHT_REAR_MOTOR_SIGN`。
- 如果 TB6612 IN01/IN02 接线对调，也可以在 `motor_control()` 中对 GPIO 顺序做调整。

### 5.2 更改编码器接口

修改位置：

- `Src/tim.c` 或 CubeMX
- `bsp/encoder.c`
- `bsp/encoder.h`
- `com/vofa.c`

当前映射：

- TIM1 -> 左后轮编码器，PA8/PA9。
- TIM3 -> 右后轮编码器，PB4/PB5。

关键函数：

```c
void encoder_start(void)
static void update_motor_pid(...)
int read_encoder_count(TIM_HandleTypeDef* htim)
```

注意事项：

- 如果编码器正向反馈为负，调整 `LEFT_REAR_ENCODER_SIGN` / `RIGHT_REAR_ENCODER_SIGN`。
- 如果某一路只有单相信号，当前保留了 `RIGHT_REAR_SINGLE_PHASE_ENABLE` 兼容开关，但正常 AB 相编码器应保持为 0。
- 更换编码器后，需要同步核对 `ENC_LINE`、`ENC_MULTIPLE`、`GEAR_RATIO`。

### 5.3 更改收球电机 PWM 引脚或控制方式

修改位置：

- `bsp/motor.c`
- `app/chassis_task.c`
- `app/ros_comm_task.c`
- `Src/tim.c` 或 CubeMX

当前映射：

- 左前收球：TIM5_CH1，PA0。
- 右前收球：TIM5_CH2，PA1。
- PWM 为低有效，`0` 表示停止，`90` 表示高速挡。

注意事项：

- 4820 蓝线 PWM 需要与黑线共地。
- 当前没有使用 FG 反馈线，因此收球电机为开环。
- 如果新电机改为高有效 PWM，必须修改 `Src/tim.c` 的极性配置和 `collector_set_pwm()` 的占空比含义。
- 如果需要闭环收球，需要新增反馈采样和 PID，不应只改挡位表。

### 5.4 更改 UART 接口

修改位置：

- `Src/usart.c` 或 CubeMX
- `app/ros_comm_task.c`
- `bsp/ps2_usart5.c`
- `Src/stm32f1xx_it.c`

当前映射：

- ROS：UART4，PC10/PC11，921600，DMA + IDLE 接收，DMA 发送。
- PS2：UART5，PC12/PD2，57600，中断逐字节接收。
- VOFA：USART2，PA2/PA3，115200。

注意事项：

- ROS 通信依赖 UART4 的 DMA RX 和 IDLE 中断，换串口时要同步替换 `huart4`、DMA 通道、中断回调入口。
- PS2 使用 `HAL_UART_RxCpltCallback()` 逐字节收帧，换串口时要同步替换 `huart5` 判断。
- VOFA 当前阻塞发送，调试时频率为 50 ms 一帧，若串口被复用可能影响实时性。

### 5.5 TIM3_CH3 / TIM3_CH4 与编码器模式冲突提醒

当前 TIM3 已配置为编码器接口模式，用于右后轮 AB 相编码器。一个定时器实例通常不能同时作为编码器模式和 PWM 输出模式使用，因此不要直接把 PB0/PB1 配置为 TIM3_CH3/TIM3_CH4 做 PWM，同时还期望 TIM3 继续做右后轮编码器。

如果需要 PB0/PB1 输出 PWM，建议：

- 改用其他未占用定时器通道。
- 或者把右后轮编码器迁移到其他定时器，再释放 TIM3。
- 修改 CubeMX 后同步检查 `Src/tim.c`、`bsp/encoder.c`、`bsp/motor.c`。

## 6. 后续如果需要更改通信协议，需要调整什么？

通信协议主要在 `app/ros_comm_task.c/.h`。

### 6.1 当前 ROS 下发控制帧

当前接收帧长度为 14 字节：

| byte | 含义 |
| --- | --- |
| 0 | 帧头 `0x7B` |
| 1 | `AutoRecharge flag`，当前留白，不参与电机控制 |
| 2 | `Security flag`，当前留白，不参与电机控制 |
| 3-6 | 左后轮目标角速度 `left_w_target`，IEEE754 float，大端，单位按当前 PID 反馈口径为 rad/s |
| 7-10 | 右后轮目标角速度 `right_w_target`，IEEE754 float，大端，单位按当前 PID 反馈口径为 rad/s |
| 11 | 收球挡位，0=不吸，1=低速，2=中速，3=高速 |
| 12 | XOR 校验，`byte0 ^ byte1 ^ ... ^ byte11` |
| 13 | 帧尾 `0x7D` |

相关宏：

```c
#define FRAME_HEADER   0X7B
#define FRAME_TAIL     0X7D
#define RECEIVE_SIZE   14
```

示例：左右轮都给 `0.3 rad/s`、收球关闭时，控制帧为：

```text
7B 00 00 3E 99 99 9A 3E 99 99 9A 00 7B 7D
```

关键函数：

- `ros_comm_recv_proc()`：帧头、帧尾、校验、字段解析、电机控制入口。
- `check_sum()`：XOR 校验。
- `ros_float_be_transition()`：大端 float 转 STM32 小端 float。
- `ros_set_collector_level()`：收球挡位到 PWM。
- `ros_comm_recv_idle_cb()`：UART4 IDLE 中断收到一帧后的长度计算。
- `ros_comm_task()`：等待串口帧、解析、重新启动 DMA、周期发送回传帧。

当前实现注意点：

- UART4 波特率在 `Src/usart.c` 中实际为 `921600`，不是早期文档中的 `115200`。
- IDLE 回调只在本次 DMA 收到长度等于 `RECEIVE_SIZE` 时复制帧并唤醒任务；短帧、长帧、粘包不会在当前实现中重组解析。
- `.h` 里的 `recv_data_t.control_str.linear_x/angular_z` 字段名是历史残留；`ros_comm_recv_proc()` 实际把 byte3-6 写入左轮 PID 目标，把 byte7-10 写入右轮 PID 目标。
- `AutoRecharge flag` 和 `Security flag` 只是取出后 `(void)`，当前不影响电机控制。
- 只有 `chassis_control_source == CHASSIS_CONTROL_SOURCE_ROS` 时，解析出的左右轮目标才会写入 `chassis.motor1_pid[]`。

协议修改时必须同步检查：

1. `RECEIVE_SIZE` 是否变化。
2. `recv_data_t` 的 `buffer` 长度和字段说明是否变化。
3. `ros_comm_recv_proc()` 中帧头、帧尾、校验 byte 位置是否变化。
4. `check_sum()` 的参与字节数是否变化。
5. 左右轮目标速度的数据类型、字节序、单位和缩放比例是否变化。
6. 收球挡位 byte 位置和挡位表是否变化。
7. 上层 ROS 端发送脚本是否与 MCU 端保持一致。

### 6.2 当前 ROS 回传帧

当前回传帧长度为 34 字节：

| byte | 含义 |
| --- | --- |
| 0 | 帧头 `0x7B` |
| 1-4 | IMU 加速度 x，IEEE754 float，大端 |
| 5-8 | IMU 加速度 y，IEEE754 float，大端 |
| 9-12 | IMU 加速度 z，IEEE754 float，大端 |
| 13-16 | IMU 角速度 x，IEEE754 float，大端 |
| 17-20 | IMU 角速度 y，IEEE754 float，大端 |
| 21-24 | IMU 角速度 z，IEEE754 float，大端 |
| 25-28 | 左后轮实际角速度，IEEE754 float，大端 |
| 29-32 | 右后轮实际角速度，IEEE754 float，大端 |
| 33 | 帧尾 `0x7D` |

相关代码：

- `app/ros_comm_task.h`：`TRANSMIT_SIZE`、`trans_data_t`。
- `app/ros_comm_task.c`：`data_transition()`。

注意事项：

- `TRANSMIT_SIZE` 当前为 `34`。
- 当前回传帧没有 XOR/CRC 校验位，byte33 直接是帧尾。
- 回传速度来自 `chassis.motor1_pid[MOTOR_LEFT_REAR].actual` 和 `chassis.motor1_pid[MOTOR_RIGHT_REAR].actual`，不是 `chassis.cur_vx/cur_vz`。
- IMU 数据来自 `usart2_dma_comm` 解析出的 `_imu.accel[]` 和 `_imu.gyro[]`。
- `ros_comm_task()` 每轮调用 `data_transition()`，当 `uart4_tx_busy == 0` 时通过 `HAL_UART_Transmit_DMA()` 发出 34 字节；TX 完成后由 `ros_uart4_tx_cplt_callback()` 清忙标志。

### 6.3 通信调试变量

`app/ros_comm_task.h` 中还声明了 `ros_rx_debug_*`，但当前 `app/ros_comm_task.c` 没有完整定义和维护这些变量，解析函数里只有一个同名局部 `ros_rx_debug_calc_checksum`。因此不要把这些变量当作当前 UART4 联调的可靠观测入口。

当前更可靠的检查点：

- UART4 RX：看 `recv_size`、`ros_uart4_rx_frame_ready`、`recv_data.buffer[]`。
- 控制目标：看全局 `left_w_target`、`right_w_target`，以及 `chassis.motor1_pid[MOTOR_LEFT_REAR].target`、`chassis.motor1_pid[MOTOR_RIGHT_REAR].target`。
- 回传状态：用串口助手或上层解析器按 34 字节帧检查 `send_data.buffer[]`。

## 7. PS2 手柄控制说明

PS2 数据格式由 `bsp/ps2_usart5.c` 解析，示例：

```text
HUB0_Joystick data: x01 x80 x80 x80 x80 x00 x00 x00
```

当前控制逻辑：

- 左摇杆 Y：前进/后退。
- 左摇杆 X：差速转向。
- X 键：收球关闭。
- Y 键：收球 30。
- B 键：收球 60。
- A 键：收球 90。
- 手柄所有输入回零超过 100 ms 后，`remote_stopped_flag = 1`，PS2 控制源下触发停车。

相关文件：

- `bsp/ps2_usart5.c`：UART5 接收和文本解析。
- `bsp/ps2_usart.h`：按键宏和 `PS2_HandleTypeDef`。
- `app/chassis_task.c`：`data_parsing_speed()` 将 PS2 状态转换为底盘速度。

## 8. PID 与编码器闭环说明

当前两路后轮使用速度 PID，收球电机不使用 PID。

PID 初始化位置：

- `app/chassis_task.c`：`motor_pid_init()`。

PID 参数位置：

- `app/chassis_task.h`

```c
#define CHASSIS_SPEED_PID_KP       70.0f
#define CHASSIS_SPEED_PID_KI       8.0f
#define CHASSIS_SPEED_PID_KD       0.0f
#define CHASSIS_SPEED_PID_MAX_OUT  100.0f
```

PID 计算位置：

- `bsp/encoder.c`：`HAL_TIM_PeriodElapsedCallback()` 中 TIM6 分支。

当前 TIM6 周期：

- `Src/tim.c`：TIM6 Prescaler=7199，Period=199，对应约 20 ms。
- `bsp/motor.h`：`CAPTURE_PERIOD = 0.02f`，必须与 TIM6 实际周期一致。

如修改 TIM6 周期，必须同步修改 `CAPTURE_PERIOD`，否则编码器速度计算会错误。

## 9. VOFA 调试说明

VOFA 输出文件：

- `com/vofa.c/.h`

输出串口：

- USART2，PA2/PA3，115200。

输出格式：

```text
:ch0,ch1,ch2,...,ch11\n
```

当前通道含义：

| 通道 | 变量 | 含义 |
| --- | --- | --- |
| ch0 | `a` | 左后轮目标速度 m/s |
| ch1 | `b` | 左后轮实际速度 m/s |
| ch2 | `c` | 左后轮 PID 输出 |
| ch3 | `d` | 右后轮目标速度 m/s |
| ch4 | `e` | 右后轮实际速度 m/s |
| ch5 | `f` | 右后轮 PID 输出 |
| ch6 | `g` | TIM1 左后轮原始编码器计数 |
| ch7 | `h` | TIM3 右后轮原始编码器计数 |
| ch8 | `i` | PB4 TIM3_CH1 当前电平 |
| ch9 | `j` | PB5 TIM3_CH2 当前电平 |
| ch10 | `k` | PA8 TIM1_CH1 当前电平 |
| ch11 | `l` | PA9 TIM1_CH2 当前电平 |

`a~l` 是底盘/编码器调试观测变量，后续稳定后可按调试需求保留或删除。

## 10. 常见修改场景速查

| 修改目标 | 优先检查文件 |
| --- | --- |
| 修改轮距 | `app/chassis_task.h` |
| 修改轮径、减速比、电机 RPM、编码器线数 | `bsp/motor.h` |
| 调 PID | `app/chassis_task.h`、`com/vofa.c` |
| 电机转向反了 | `bsp/motor.h`、`bsp/motor.c` |
| 编码器速度正负反了 | `bsp/encoder.h` |
| 换后轮 PWM 引脚 | CubeMX、`Src/tim.c`、`bsp/motor.c` |
| 换编码器定时器 | CubeMX、`Src/tim.c`、`bsp/encoder.c` |
| 换 ROS 串口 | CubeMX、`Src/usart.c`、`app/ros_comm_task.c`、`Src/stm32f1xx_it.c` |
| 修改 ROS 下发协议 | `app/ros_comm_task.h`、`app/ros_comm_task.c` |
| 修改 ROS 回传协议 | `app/ros_comm_task.h`、`app/ros_comm_task.c` 的 `data_transition()` |
| 修改 PS2 按键/摇杆格式 | `bsp/ps2_usart5.c`、`bsp/ps2_usart.h` |
| 修改收球挡位 | `app/ros_comm_task.c`、`app/chassis_task.c` |
| 修改 VOFA 通道 | `com/vofa.c` |

## 11. 修改后验证清单

每次修改结构、硬件、通信协议后，建议至少完成以下检查。

### 11.1 编译检查

- 使用 Keil 编译工程 `MDK-ARM/1_template_led.uvprojx`。
- 确认结果为 `0 Error(s), 0 Warning(s)`。
- 如果改了 CubeMX 配置，确认用户代码仍在 `USER CODE BEGIN/END` 区域内，没有被重新生成覆盖。

### 11.2 后轮方向检查

- 架空底盘，避免车轮落地误动作。
- 给定小的正向 `vx`。
- 确认左右后轮都朝前进方向转动。
- 如果某侧电机方向反，先改 `LEFT_REAR_MOTOR_SIGN` / `RIGHT_REAR_MOTOR_SIGN`。
- 如果某侧实际速度符号反，改 `LEFT_REAR_ENCODER_SIGN` / `RIGHT_REAR_ENCODER_SIGN`。

### 11.3 PID 反馈检查

- 打开 VOFA。
- 观察 ch0/ch1 和 ch3/ch4，确认目标速度和实际速度同号且能跟随。
- 观察 ch2/ch5，确认 PID 输出没有长期饱和。
- 如果电机有抖动、过冲、响应慢，再调整 `CHASSIS_SPEED_PID_KP/KI/KD`。

### 11.4 PS2 控制检查

- 确认 UART5 接收正常，`uart5_rx_finish` 能置位。
- 左摇杆前推：小车前进。
- 左摇杆后推：小车后退。
- 左摇杆左/右推：小车转向，内侧轮不应直接停止或反转。
- X/Y/B/A：收球电机分别为 0/30/60/90。
- 手柄松开超过 100 ms 后，PS2 控制源下应停车。

### 11.5 ROS 串口检查

- 确认上层板串口参数为 921600，8N1。
- 发送 14 字节控制帧，byte0 为 `0x7B`，byte13 为 `0x7D`。
- 确认 byte12 为 byte0 到 byte11 的 XOR。
- 确认 byte3-6 / byte7-10 分别是左、右后轮目标角速度 float 大端，而不是 `linear.x` / `angular.z`。
- 观察 `left_w_target`、`right_w_target` 或 `chassis.motor1_pid[].target` 是否与上层发送一致。
- 短帧、长帧、粘包当前不会被重组解析，串口助手调试时一次只发完整 14 字节帧。
- 若 `chassis_control_source != CHASSIS_CONTROL_SOURCE_ROS`，即使通信解析成功，也不会写入底盘速度。

### 11.6 收球电机检查

- 先架空或断开机械负载测试。
- 发送收球挡位 0/1/2/3。
- 确认两路 TIM5 PWM 输出变化。
- 确认左右收球电机转向符合收球方向。
- 如电机完全不转，重点检查蓝线 PWM 偏置、黑线共地、黄线方向线接法。

### 11.7 回传帧检查

- 确认 UART4 周期回传 34 字节。
- 确认 byte0 为 `0x7B`，byte33 为 `0x7D`。
- 按 8 个大端 float 解析 byte1-32：IMU 加速度 3 个、IMU 角速度 3 个、左右后轮实际角速度 2 个。
- 当前回传帧没有 XOR/CRC 校验位，上层解析时不要按旧 24 字节协议取 byte22 校验。
- 若上层 ROS 对速度单位或比例有要求，核对 `data_transition()` 中左右轮 `actual` 的单位口径。

## 12. 接手建议

1. 先不要同时修改结构、硬件和协议。每次只改一个方向，编译和实车验证通过后再继续。
2. 换电机或轮径后，先确认编码器速度换算和方向，再调 PID。
3. 修改 ROS 协议时，先用串口调试助手验证 14 字节下发帧和 34 字节回传帧，再接 ROS 节点。
4. 修改 CubeMX 后，重点检查 `Src/tim.c`、`Src/usart.c`、`Src/stm32f1xx_it.c` 是否与应用层代码匹配。
5. `ros_rx_debug_*` 当前不是可靠调试入口；如果后续要用，先在 `app/ros_comm_task.c` 补齐定义和更新逻辑。
