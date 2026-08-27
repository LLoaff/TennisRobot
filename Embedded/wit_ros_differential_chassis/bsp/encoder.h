#ifndef __ENCODER_H
#define __ENCODER_H

#include "tim.h"
#include "motor.h"

// 编码器换算后的轮速(m/s)反馈限幅，与后轮 JGB37-520 理论最大线速度同一量纲。
#define ENCODER_ACTUAL_SPEED_LIMIT_MPS  (MOTOR_MAX_LINEAR_SPEED)

// 编码器方向修正。若电机按正向运行时某路 actual 为负，只需要把对应值改成 -1。
#define LEFT_REAR_ENCODER_SIGN          (-1.0f)  // TIM1：左后轮
#define RIGHT_REAR_ENCODER_SIGN         (1.0f)  // TIM3：右后轮

// 右后轮 TIM3 使用 AB 双相测速。
#define RIGHT_REAR_SINGLE_PHASE_ENABLE  0
#define RIGHT_REAR_SINGLE_PHASE_SCALE   2.0f

extern int read_encoder_count(TIM_HandleTypeDef* htim);

extern void encoder_start(void);

#endif
