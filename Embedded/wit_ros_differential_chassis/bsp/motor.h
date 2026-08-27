#ifndef __MOTOR_H
#define __MOTOR_H

#include "stdint.h"
#include "chassis_mode.h"

// ==================== 后轮电机 / 轮子 / 编码器测速参数 ====================
#define ENC_LINE            11.0f     // 电机转子编码器线数
#define ENC_MULTIPLE        4.0f      // 4倍频
#define PI                  3.1415926f
#define GEAR_RATIO          90.0f     // 差速电机减速比
#define WHEEL_DIAMETER      0.095f    // 轮子直径 95mm
#define COLLECTOR_ROLLER_DIAMETER  0.0567f  // 收球辊等效直径
#define MOTOR_OUTPUT_RPM    111.0f    // 新电机输出轴空载转速 111RPM
#define MOTOR_MAX_LINEAR_SPEED  ((MOTOR_OUTPUT_RPM * PI * WHEEL_DIAMETER) / 60.0f) // 理论最大线速度(m/s)
#define COLLECTOR_MAX_LINEAR_SPEED  ((MOTOR_OUTPUT_RPM * PI * COLLECTOR_ROLLER_DIAMETER) / 60.0f)
// #define CAPTURE_PERIOD      0.02f     // 20ms
#define CAPTURE_PERIOD      0.02f     // 20ms
#define MOTOR_PWM_MAX       100       // TIM2 四路 PWM 占空比上限，当前自动重装载值约为 99
#define COLLECTOR_PWM_MAX   100       // 4820 无刷低有效 PWM 调速范围：0%~100%

// 后轮电机物理前进方向修正。两侧电机镜像安装时，通常需要一侧取反。
#define LEFT_REAR_MOTOR_SIGN   (-1)
#define RIGHT_REAR_MOTOR_SIGN  (1)

void motor_init(void);
void motor_control(Chassis_TypeDef* chassis);
void collector_pwm_set(uint16_t left_pwm, uint16_t right_pwm);
void collector_pwm_stop(void);
#endif
