#ifndef __CHASSIS_MODE_H
#define __CHASSIS_MODE_H

#include "stdint.h"

#include "pid.h"
typedef struct
{
    int16_t speed;         // 最终输出值
	int16_t target_speed;  // 目标速度

} Motor_TypeDef;

// 电机数组索引：后轮为两驱差速底盘，前轮为收球机构。
typedef enum {
    MOTOR_LEFT_REAR = 0,              // TIM1 编码器：左后驱动轮，参与 PID
    MOTOR_RIGHT_REAR,                 // TIM3 编码器：右后驱动轮，参与 PID
    MOTOR_LEFT_FRONT_COLLECTOR,       // TIM5_CH1(PA0)：左前 4820 无刷收球电机，开环 PWM
    MOTOR_RIGHT_FRONT_COLLECTOR,      // TIM5_CH2(PA1)：右前 4820 无刷收球电机，开环 PWM
    MOTOR_COUNT
} motor_index_t;

#define CHASSIS_DRIVE_MOTOR_COUNT  2
#define CHASSIS_PID_MOTOR_COUNT    CHASSIS_DRIVE_MOTOR_COUNT

// 定义底盘四种工作模式
typedef enum {
    CHASSIS_MODE_STOP = 0,        // 停止
    CHASSIS_MODE_ONLY_FORWARD,    // 纯前进后退
    CHASSIS_MODE_FORWARD_TURN,    // 前进/后退 + 转向差速转向
    CHASSIS_MODE_ROTATE,          // 原地旋转    
} chassis_mode_typedef;

// 底盘控制结构体（包含模式 + 所有控制量）
typedef struct {
    
    chassis_mode_typedef mode;                         // 当前底盘模式
    pid_typedef motor1_pid[CHASSIS_PID_MOTOR_COUNT];   // 2 路后轮 JGB37-520 编码器电机速度 PID
    Motor_TypeDef motor[MOTOR_COUNT];                  // 2 路 TB6612 后轮 + 2 路 TIM5 收球 PWM

    float vx;           // x方向速度 (m/s)
    float vy;           // 两轮差速底盘无横移能力，保持为 0
    float vz;           // z方向角速度(rad/s)

    float cur_vx;		// 当前x方向的实际速度(m/s)
    float cur_vy;		// 两轮差速底盘无横移速度，保持为 0
    float cur_vz;		// 当前z方向角速度(rad/s)
} Chassis_TypeDef;

// 全局底盘结构体
extern Chassis_TypeDef chassis;

#endif


