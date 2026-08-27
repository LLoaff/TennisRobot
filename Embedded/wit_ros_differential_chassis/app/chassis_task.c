#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "string.h"
#include "tim.h"

#include "chassis_task.h"
#include "motor.h"
#include "ps2_usart.h"
#include "encoder.h"
#include "com_debug.h"
#include "pid.h"
#include "math.h"
#include "chassis_mode.h"
#include "mid_key.h"
#include "app_key.h"
#include "stdlib.h"

/*
 * 底盘任务总流程：
 * 1. 初始化后轮 TIM2 PWM、收球 TIM5 PWM、两路后轮编码器和两路速度 PID。
 * 2. 根据 chassis_control_source 选择 PS2 或 ROS 作为速度指令来源。
 * 3. 将 vx / vz 分解为左右后轮目标线速度，写入 PID target。
 * 4. 编码器采样、PID 计算和 PWM 输出在 encoder.c 的 TIM6 中断中完成。
 * 5. 前方两个 4820 收球电机不做 PID，直接用 TIM5_CH1/CH2 输出开环 PWM。
 */
// VOFA 调试观测变量，后续稳定后可按调试需求保留或删除。
float a,b,c,d,e,f,g,h,i,j,k,l;

Chassis_TypeDef chassis;
volatile chassis_control_source_t chassis_control_source = CHASSIS_CONTROL_SOURCE_ROS;

static void chassis_init(void);
static void motor_pid_init(Chassis_TypeDef* chassis);
static void data_parsing_speed(PS2_HandleTypeDef* ps2);
static void chassis_debug_send(void);
static void decompose_and_normalize(Chassis_TypeDef *chassis);
static float limit_chassis_float(float value, float min, float max);
static void set_chassis_speed_from_wheels(float left_speed, float right_speed);

void chassis_task(void const * argument)
{
	user_button_init();
    chassis_init();
    while(1)
	{
        // UART5 收到 PS2 手柄文本帧后先解析；只有控制源为 PS2 时才写入底盘目标速度。
        if(uart5_rx_finish == 1)
	    {
            data_flag = 0;
			ps2_parse_data(uart5_rx_buf);
			uart5_rx_finish = 0;
			memset(uart5_rx_buf, 0, RX_BUF_SIZE);
			if(chassis_control_source == CHASSIS_CONTROL_SOURCE_PS2 && remote_stopped_flag == 0)
			{
				if(data_flag == 1)
				{
				    data_parsing_speed(&ps2);
				    // decompose_and_normalize(&chassis);
			        data_flag = 0;
				}
			}
            else if(chassis_control_source == CHASSIS_CONTROL_SOURCE_PS2)
            {
			    chassis.vx = 0;
                chassis.vy = 0;
                chassis.vz = 0;
				decompose_and_normalize(&chassis);
			}
            else if(chassis_control_source == CHASSIS_CONTROL_SOURCE_ROS){

            }
            else
            {
                decompose_and_normalize(&chassis);
            }
		}
        else if(chassis_control_source == CHASSIS_CONTROL_SOURCE_ROS){

        }
	    else
        {
		    decompose_and_normalize(&chassis);
	    }
//	    compose_from_motor(&chassis);

        // chassis_debug_send();
        osDelay(10); 
    }
}

static void chassis_init(void)
{
    // TIM2 用于后轮 PWM；TIM5 用于收球 PWM；TIM1/TIM3 用于后轮编码器。
	usart_rx_init();
    motor_init();									
    encoder_start();							 
	motor_pid_init(&chassis);					

    // 上电后先清零底盘目标速度、反馈速度，避免残留值导致误动作。
	chassis.vx = 0;
	chassis.vy = 0;
	chassis.vz = 0;
	chassis.cur_vx = 0;
	chassis.cur_vy = 0;
	chassis.cur_vz = 0;
	collector_set_pwm(COLLECTOR_DEFAULT_PWM);
}

static void motor_pid_init(Chassis_TypeDef* chassis)
{
    // 增量式速度环初值：先用 PI 跑通方向和基本跟随，后续再用 VOFA 细调。
    // 仅两个后轮 JGB37-520 + AB 相编码器使用速度 PID。
    for (int i = 0; i < CHASSIS_PID_MOTOR_COUNT; i++) {
        pid_init(&chassis->motor1_pid[i],
                 CHASSIS_SPEED_PID_KP,
                 CHASSIS_SPEED_PID_KI,
                 CHASSIS_SPEED_PID_KD,
                 CHASSIS_SPEED_PID_MAX_OUT);
    }
}

static void data_parsing_speed(PS2_HandleTypeDef* ps2)
{
	if(ps2->frame_id != 0x01 && ps2->frame_id != 0x02) return;

    // PS2 左摇杆映射到两轮差速目标。横向打满时不原地反转，而是让内侧轮保持最低前进速度。
    float forward = limit_chassis_float(-(float)ps2->ly / 128.0f, -1.0f, 1.0f);
    float turn = limit_chassis_float(-(float)ps2->lx / 128.0f, -1.0f, 1.0f);
    float forward_abs = fabsf(forward);
    float turn_abs = fabsf(turn);

    if (forward_abs < CHASSIS_STICK_DEADBAND) {
        forward = 0.0f;
        forward_abs = 0.0f;
    }
    if (turn_abs < CHASSIS_STICK_DEADBAND) {
        turn = 0.0f;
        turn_abs = 0.0f;
    }

    if (forward_abs == 0.0f && turn_abs == 0.0f) {
        set_chassis_speed_from_wheels(0.0f, 0.0f);
    } else {
        float speed_ratio = fmaxf(forward_abs, turn_abs);
        float outer_speed = speed_ratio * MAX_WHEEL_SPEED;
        float inner_speed = outer_speed;
        float direction = (forward < 0.0f) ? -1.0f : 1.0f;

        if (turn_abs > 0.0f) {
            inner_speed = outer_speed * (1.0f - turn_abs);

            if (outer_speed >= CHASSIS_TURN_INNER_MIN_SPEED &&
                inner_speed < CHASSIS_TURN_INNER_MIN_SPEED) {
                inner_speed = CHASSIS_TURN_INNER_MIN_SPEED;
            }
            if (inner_speed > outer_speed) {
                inner_speed = outer_speed;
            }
        }

        if (turn > 0.0f) {
            // 左转：左后轮为内侧轮，右后轮为外侧轮。
            set_chassis_speed_from_wheels(direction * inner_speed,
                                          direction * outer_speed);
        } else if (turn < 0.0f) {
            // 右转：右后轮为内侧轮，左后轮为外侧轮。
            set_chassis_speed_from_wheels(direction * outer_speed,
                                          direction * inner_speed);
        } else {
            set_chassis_speed_from_wheels(direction * outer_speed,
                                          direction * outer_speed);
        }
    }

    switch(ps2->right_key)
    {
        case 3: // X
            collector_set_pwm(0);
            break;
        case 1: // Y
            collector_set_pwm(30);
            break;
        case 4: // B
            collector_set_pwm(60);
            break;
        case 2: // A
            collector_set_pwm(90);
            break;
        default:
            break;
    }
}

static float limit_chassis_float(float value, float min, float max)
{
    if (value > max) return max;
    if (value < min) return min;
    return value;
}

static void set_chassis_speed_from_wheels(float left_speed, float right_speed)
{
    // 从左右轮线速度反解车体 vx/vz，继续复用统一的差速分解和 PID 输出链路。
    left_speed = limit_chassis_float(left_speed, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);
    right_speed = limit_chassis_float(right_speed, -MAX_WHEEL_SPEED, MAX_WHEEL_SPEED);

    chassis.vx = (left_speed + right_speed) * 0.5f;
	chassis.vy = 0.0f;
	chassis.vz = (right_speed - left_speed) / DIFF_WHEEL_TRACK;
}

void motor_pid_test(void)
{
    static int step = 0;

    // 手动阶跃测试左右后轮 PID，用于观察目标速度和实际速度跟随情况。
    step++;
    if (step > 4) step = 0;

    switch(step)
    {
        case 0: 
			chassis.motor1_pid[MOTOR_LEFT_REAR].target = -1.0f; 
			chassis.motor1_pid[MOTOR_RIGHT_REAR].target = -1.0f;
			break;
        case 1: 
			chassis.motor1_pid[MOTOR_LEFT_REAR].target = -0.5f; 
			chassis.motor1_pid[MOTOR_RIGHT_REAR].target = -0.5f; 
			break;
        case 2: 
			chassis.motor1_pid[MOTOR_LEFT_REAR].target =  0.0f; 
			chassis.motor1_pid[MOTOR_RIGHT_REAR].target =  0.0f; 
			break;
        case 3: 
			chassis.motor1_pid[MOTOR_LEFT_REAR].target =  0.5f; 
			chassis.motor1_pid[MOTOR_RIGHT_REAR].target =  0.5f;
			break;
        case 4: 
			chassis.motor1_pid[MOTOR_LEFT_REAR].target =  1.0f; 
			chassis.motor1_pid[MOTOR_RIGHT_REAR].target =  1.0f; 
			break;
        default:
            break;
    }

    #if DEBUG_TEST == 0
    // vofa_printf()
    #endif 
}

static void decompose_and_normalize(Chassis_TypeDef *chassis)
{
    // 两轮差速运动学：左/右后轮线速度 = 车体线速度 +/- 角速度 * 轮距 / 2。
    chassis->vy = 0.0f;
    float half_track = DIFF_WHEEL_TRACK * 0.5f;
    float motor_speed[CHASSIS_DRIVE_MOTOR_COUNT];
    motor_speed[MOTOR_LEFT_REAR] = chassis->vx - chassis->vz * half_track;
    motor_speed[MOTOR_RIGHT_REAR] = chassis->vx + chassis->vz * half_track;

    float max_abs = fabsf(motor_speed[MOTOR_LEFT_REAR]);
    max_abs = fmaxf(max_abs, fabsf(motor_speed[MOTOR_RIGHT_REAR]));

    // 如果任一侧轮速超过物理上限，按比例缩放左右轮，保持转向比例不变。
    if (max_abs > MAX_WHEEL_SPEED) {
        float scale = MAX_WHEEL_SPEED / max_abs;
        for (int i = 0; i < CHASSIS_DRIVE_MOTOR_COUNT; i++) {
            motor_speed[i] *= scale;
        }
    }

    // 这里只写 PID 目标值；实际速度读取、PID 输出和 PWM 更新在 encoder.c 中断里执行。
    for (int i = 0; i < CHASSIS_DRIVE_MOTOR_COUNT; i++) {
        chassis->motor1_pid[i].target = motor_speed[i];
    }
}

void collector_set_speed(float speed_mps)
{
    // 兼容旧速度接口：正速度按比例映射到 0~100% 低有效开环 PWM；0 或负值停止。
    if (speed_mps <= 0.0f) {
        collector_stop();
        return;
    }
    if (speed_mps > COLLECTOR_MAX_LINEAR_SPEED) {
        speed_mps = COLLECTOR_MAX_LINEAR_SPEED;
    }

    uint16_t pwm = (uint16_t)((speed_mps / COLLECTOR_MAX_LINEAR_SPEED) * (float)COLLECTOR_PWM_MAX + 0.5f);
    collector_set_pwm(pwm);
}

void collector_set_pwm(uint16_t pwm)
{
    // 4820 PWM 调速有效范围为 0%~100%，TIM5 输出为低有效。
    if (pwm > COLLECTOR_PWM_MAX) {
        pwm = COLLECTOR_PWM_MAX;
    }

    chassis.motor[MOTOR_LEFT_FRONT_COLLECTOR].speed = (int16_t)pwm;
    chassis.motor[MOTOR_RIGHT_FRONT_COLLECTOR].speed = (int16_t)pwm;
    collector_pwm_set(pwm, pwm);
}

void collector_stop(void)
{
    // 停止前方两个收球电机，不影响左右后轮底盘闭环。
    chassis.motor[MOTOR_LEFT_FRONT_COLLECTOR].speed = 0;
    chassis.motor[MOTOR_RIGHT_FRONT_COLLECTOR].speed = 0;
    collector_pwm_stop();
}
