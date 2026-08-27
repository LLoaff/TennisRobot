#include "motor.h"
#include "stm32f1xx_hal.h"
#include "com_debug.h"
#include "tim.h"
#include "calc_fun.h"

// 将有符号速度/PWM 命令转为 TB6612 使用的占空比绝对值。
static uint16_t motor_abs_pwm(int16_t speed)
{
    uint16_t pwm = (uint16_t)abs_int(speed);
    return (pwm > MOTOR_PWM_MAX) ? MOTOR_PWM_MAX : pwm;
}

static void tb6612_set_motor(GPIO_TypeDef* in02_port, uint16_t in02_pin,
                             GPIO_TypeDef* in01_port, uint16_t in01_pin,
                             TIM_HandleTypeDef* pwm_tim, uint32_t pwm_channel,
                             int16_t speed)
{
    // TB6612 方向由 IN01/IN02 决定，PWM 只负责占空比；speed 的符号表示方向。
    if (speed > 0)
    {
        HAL_GPIO_WritePin(in02_port, in02_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in01_port, in01_pin, GPIO_PIN_SET);
    }
    else if (speed < 0)
    {
        HAL_GPIO_WritePin(in02_port, in02_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(in01_port, in01_pin, GPIO_PIN_RESET);
    }
    else
    {
        HAL_GPIO_WritePin(in02_port, in02_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(in01_port, in01_pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(pwm_tim, pwm_channel, motor_abs_pwm(speed));
}

void motor_init(void)
{
    // 两路后轮 TB6612 PWM 输出来自 TIM2：
    // CH1 -> TB6612_1_A（右后轮），CH3 -> TB6612_2_B（左后轮）。
    // 两路 4820 无刷收球电机低有效 PWM 输出来自 TIM5：
    // CH1(PA0) -> 左前收球，CH2(PA1) -> 右前收球。
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim5, TIM_CHANNEL_2);

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, 0);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, 0);

    // 开启两片 TB6612（高电平启动）。
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_15, GPIO_PIN_SET);
}

void motor_control(Chassis_TypeDef* chassis)
{
    // TIM1 编码器：左后轮，TB6612_2_B02/B01，PWM TIM2_CH3。
    tb6612_set_motor(GPIOC, GPIO_PIN_8,
                     GPIOC, GPIO_PIN_9,
                     &htim2, TIM_CHANNEL_3,
                     chassis->motor[MOTOR_LEFT_REAR].speed);

    // TIM3 编码器：右后轮，TB6612_1_A02/A01，PWM TIM2_CH1。
    tb6612_set_motor(GPIOC, GPIO_PIN_14,
                     GPIOC, GPIO_PIN_13,
                     &htim2, TIM_CHANNEL_1,
                     chassis->motor[MOTOR_RIGHT_REAR].speed);
}

static uint16_t collector_limit_pwm(uint16_t pwm)
{
    return (pwm > COLLECTOR_PWM_MAX) ? COLLECTOR_PWM_MAX : pwm;
}

void collector_pwm_set(uint16_t left_pwm, uint16_t right_pwm)
{
    // TIM5 配置为低有效 PWM；占空比含义由 collector_set_pwm() 统一封装。
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_1, collector_limit_pwm(left_pwm));
    __HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_2, collector_limit_pwm(right_pwm));
}

void collector_pwm_stop(void)
{
    collector_pwm_set(0, 0);
}
