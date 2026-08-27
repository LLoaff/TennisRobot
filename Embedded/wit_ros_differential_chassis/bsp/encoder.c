#include "encoder.h"
#include "stm32f1xx_hal.h"
#include "tim.h"
#include "chassis_task.h"
#include "math.h"

static float Encoder_Calc_Mps_By_Diameter(float pulse, float diameter)
{
    return (pulse * PI * diameter) / (ENC_LINE * ENC_MULTIPLE * GEAR_RATIO * CAPTURE_PERIOD);
}

float Encoder_Calc_Mps(float pulse)
{
    return Encoder_Calc_Mps_By_Diameter(pulse, WHEEL_DIAMETER);
}

float limit_float(float value, float min, float max)
{
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

#if CHASSIS_REMOTE_OPEN_LOOP_ENABLE
static int16_t motor_target_to_pwm(float target, int motor_sign)
{
    target = limit_float(target, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);
    float pwm = (target / MAX_WHEEL_SPEED) * (float)MOTOR_PWM_MAX;
    return (int16_t)pwm * motor_sign;
}
#endif

static void update_motor_pid(motor_index_t motor,
                             TIM_HandleTypeDef* htim,
                             float encoder_sign,
                             int motor_sign,
                             float diameter)
{
    int raw_count = read_encoder_count(htim);
    float feedback_count = (float)raw_count;

#if RIGHT_REAR_SINGLE_PHASE_ENABLE
    if (motor == MOTOR_RIGHT_REAR) {
        feedback_count = fabsf(feedback_count) * RIGHT_REAR_SINGLE_PHASE_SCALE;
        if (chassis.motor1_pid[motor].target < -PID_INC_VEL_DEADBAND_MS) {
            feedback_count = -feedback_count;
        }
    }
#endif

    float actual = encoder_sign * feedback_count;
    actual = actual * 2.0f * PI / (ENC_LINE * ENC_MULTIPLE * GEAR_RATIO * CAPTURE_PERIOD);

    chassis.motor1_pid[motor].actual = actual;

    if (fabsf(chassis.motor1_pid[motor].target) < PID_INC_VEL_DEADBAND_MS){
        chassis.motor1_pid[motor].out = 0.0f;
        chassis.motor1_pid[motor].err = 0.0f;
        chassis.motor1_pid[motor].last_err = 0.0f;
        chassis.motor1_pid[motor].prev_err = 0.0f;
        chassis.motor[motor].speed = 0;
        return;
    }

#if CHASSIS_REMOTE_OPEN_LOOP_ENABLE
    chassis.motor1_pid[motor].out =
        (chassis.motor1_pid[motor].target / MAX_WHEEL_SPEED) * (float)MOTOR_PWM_MAX;
    chassis.motor[motor].speed = motor_target_to_pwm(chassis.motor1_pid[motor].target, motor_sign);
#else
    chassis.motor[motor].speed = (int16_t)pid_calc(&chassis.motor1_pid[motor]) * motor_sign;
#endif
}

void encoder_start(void)
{
    // 两路 JGB37-520 AB 相增量编码器：
    // TIM1 -> 左后轮，TIM3 -> 右后轮。
    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);

    HAL_TIM_Base_Start_IT(&htim6);
}

int read_encoder_count(TIM_HandleTypeDef* htim)
{
    int temp = (short)__HAL_TIM_GetCounter(htim);
    __HAL_TIM_SetCounter(htim, 0);
    return temp;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6)
    {
        // 左/右后轮：参与差速底盘闭环与里程计。
        update_motor_pid(MOTOR_LEFT_REAR, &htim1,
                         LEFT_REAR_ENCODER_SIGN,
                         LEFT_REAR_MOTOR_SIGN,
                         WHEEL_DIAMETER);
        update_motor_pid(MOTOR_RIGHT_REAR, &htim3,
                         RIGHT_REAR_ENCODER_SIGN,
                         RIGHT_REAR_MOTOR_SIGN,
                         WHEEL_DIAMETER);

        float left_speed = chassis.motor1_pid[MOTOR_LEFT_REAR].actual;
        float right_speed = chassis.motor1_pid[MOTOR_RIGHT_REAR].actual;


        // 两轮差速里程计反解：前进速度、横向速度、角速度。
        // chassis.cur_vx = (left_speed + right_speed) * 0.5f;
        // chassis.cur_vy = 0.0f;
        // chassis.cur_vz = (right_speed - left_speed) / DIFF_WHEEL_TRACK;

        motor_control(&chassis);
    }
}
