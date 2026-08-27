#ifndef __CHASSIS_TASK
#define __CHASSIS_TASK

#include "pid.h"
#include "motor.h"
#include "stm32f1xx_hal.h"

#define LED_ON()   HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_SET)
#define LED_OFF()  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, GPIO_PIN_RESET)

// 两轮差速几何参数：左右后轮中心距，后续换底盘结构时优先确认该值。
#define DIFF_WHEEL_TRACK  0.190f
#define MAX_WHEEL_SPEED   MOTOR_MAX_LINEAR_SPEED

// 4820 收球电机为开环 PWM 控制，上电默认关闭。
#define COLLECTOR_DEFAULT_PWM    0U

typedef enum {
    CHASSIS_CONTROL_SOURCE_PS2 = 0,
    CHASSIS_CONTROL_SOURCE_ROS = 1,
} chassis_control_source_t;

// 默认控制源：PS2 用于手柄实车调试，ROS 用于上层板串口控制调试。
#ifndef CHASSIS_DEFAULT_CONTROL_SOURCE
#define CHASSIS_DEFAULT_CONTROL_SOURCE  CHASSIS_CONTROL_SOURCE_PS2
#endif

// 后轮控制方式：0=编码器 PID 闭环，1=按目标速度直接映射 PWM，仅用于硬件方向排查。
#define CHASSIS_REMOTE_OPEN_LOOP_ENABLE  0

// PS2 左摇杆到差速轮速映射参数。
#define CHASSIS_MAX_VX_FROM_STICK  (MAX_WHEEL_SPEED)
#define CHASSIS_MAX_VZ_FROM_STICK  ((2.0f * MAX_WHEEL_SPEED) / DIFF_WHEEL_TRACK)
#define CHASSIS_TURN_INNER_MIN_SPEED  0.75 * MOTOR_MAX_LINEAR_SPEED
#define CHASSIS_STICK_DEADBAND        0.03f

// 后轮速度环 PI 初值。换电机、轮径、负载后需配合 VOFA 重新整定。
#define CHASSIS_SPEED_PID_KP            50.0f
#define CHASSIS_SPEED_PID_KI            2.2f
#define CHASSIS_SPEED_PID_KD            1.0f
#define CHASSIS_SPEED_PID_MAX_OUT       100.0f


extern volatile chassis_control_source_t chassis_control_source;

void chassis_task(void const * argument);
void motor_pid_test(void);
void collector_set_speed(float speed_mps);
void collector_set_pwm(uint16_t pwm);
void collector_stop(void);

#endif
