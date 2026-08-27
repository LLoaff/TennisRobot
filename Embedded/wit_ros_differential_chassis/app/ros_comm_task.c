/*
 * MCU 与 ROS 上层板通信任务。
 * 硬件链路：上层板 USB -> 驱动板 Type-C/USB-UART -> STM32 UART4(PC10/PC11)。
 * 接收协议：14 字节控制帧，linear.x/angular.z 为大端 IEEE754 float。
 * 发送协议：保留旧项目 24 字节回传帧，用于上传底盘速度和 IMU 原始量。
 */
#include "ros_comm_task.h"
#include "usart.h"
#include "chassis_task.h"
#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "cmsis_os.h"
#include "usart2_dma_comm.h"

extern imu_data_t _imu;
// #define ROS_COMM_RX_WAIT_MS  50U
#define ROS_COMM_RX_WAIT_MS  1U

// extern imu_raw_data_t g_imu_raw_data;   // IMU 原始数据结构体
extern Chassis_TypeDef chassis;         // 底盘运动控制结构体

trans_data_t send_data;
recv_data_t recv_data;

volatile static uint8_t recv_size = 0;
static uint8_t ros_uart4_rx_dma_buf[RECEIVE_SIZE];
static uint8_t ros_uart4_rx_frame_buf[RECEIVE_SIZE];
static volatile uint8_t ros_uart4_rx_frame_ready = 0;
static volatile uint32_t ros_uart4_rx_error_count = 0;



volatile float left_w_target = 0.0f;
volatile float right_w_target = 0.0f;
static volatile uint8_t uart4_tx_busy = 0;

static SemaphoreHandle_t s_ros_uart_idle_sem = NULL;

// UART4 串口收发接口。接收使用 DMA + IDLE 中断，发送使用阻塞式 HAL_UART_Transmit。
static uint8_t usart4_dma_send(uint8_t* pdata, uint16_t len){
    if (uart4_tx_busy)
    {
        return 0;
    }

    uart4_tx_busy = 1;

    if (HAL_UART_Transmit_DMA(&huart4, pdata, len) != HAL_OK)
    {
        uart4_tx_busy = 0;
        return 0;
    }

    return 1;
}
void ros_uart4_tx_cplt_callback(void)
{
    uart4_tx_busy = 0;
}
static uint8_t _uart_recv_func(uint8_t* pdata, uint16_t len){
    (void)pdata;
    if (__HAL_UART_GET_FLAG(&huart4, UART_FLAG_IDLE) != RESET) {
        __HAL_UART_CLEAR_IDLEFLAG(&huart4); // 清除空闲标志
    }
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE); // 使能空闲中断
    if (__HAL_UART_GET_FLAG(&huart4, UART_FLAG_ORE) != RESET) {
        __HAL_UART_CLEAR_OREFLAG(&huart4);
    }
    if (__HAL_UART_GET_FLAG(&huart4, UART_FLAG_FE) != RESET) {
        __HAL_UART_CLEAR_FEFLAG(&huart4);
    }
    if (__HAL_UART_GET_FLAG(&huart4, UART_FLAG_NE) != RESET) {
        __HAL_UART_CLEAR_NEFLAG(&huart4);
    }
    return (HAL_UART_Receive_DMA(&huart4, ros_uart4_rx_dma_buf, len) == HAL_OK);
}

void ros_comm_recv_idle_cb(void) {
	if(__HAL_UART_GET_FLAG(&huart4, UART_FLAG_IDLE)){
		__HAL_UART_CLEAR_IDLEFLAG(&huart4);
		// HAL_UART_DMAStop(&huart4);
        __HAL_DMA_DISABLE(huart4.hdmarx);
		recv_size = RECEIVE_SIZE-__HAL_DMA_GET_COUNTER(huart4.hdmarx);
        CLEAR_BIT(huart4.Instance->CR3, USART_CR3_DMAR);
        huart4.RxState = HAL_UART_STATE_READY;
        huart4.hdmarx->State = HAL_DMA_STATE_READY;

        if (recv_size == RECEIVE_SIZE) {
            memcpy(ros_uart4_rx_frame_buf, ros_uart4_rx_dma_buf, RECEIVE_SIZE);
            ros_uart4_rx_frame_ready = 1;
        }

        (void)_uart_recv_func(ros_uart4_rx_dma_buf, RECEIVE_SIZE);

		if (recv_size == RECEIVE_SIZE && s_ros_uart_idle_sem != NULL) {
			BaseType_t hp = pdFALSE;
			(void)xSemaphoreGiveFromISR(s_ros_uart_idle_sem, &hp);
			portYIELD_FROM_ISR(hp);
		}
//		printf("len is %d\r\n", recv_size);
	}
}

void ros_comm_uart4_error_callback(void)
{
    ros_uart4_rx_error_count++;
    recv_size = 0;
    ros_uart4_rx_frame_ready = 0;

    CLEAR_BIT(huart4.Instance->CR3, USART_CR3_DMAR);
    if (huart4.hdmarx != NULL) {
        __HAL_DMA_DISABLE(huart4.hdmarx);
        huart4.hdmarx->State = HAL_DMA_STATE_READY;
    }
    huart4.RxState = HAL_UART_STATE_READY;
    huart4.ErrorCode = HAL_UART_ERROR_NONE;

    (void)_uart_recv_func(ros_uart4_rx_dma_buf, RECEIVE_SIZE);
}

static uint8_t check_sum(unsigned char count_num,unsigned char mode)
{
	unsigned char check_sum=0, k;
    // 对待发送数据进行异或校验
	if(mode == 1)
	for(k=0; k<count_num; k++){
	    check_sum=check_sum^send_data.buffer[k];
	}
	
    // 对接收数据进行异或校验
	if(mode == 0)
	for(k=0; k<count_num; k++){
	    check_sum=check_sum^recv_data.buffer[k];
	}
	return check_sum;
}


static void ros_set_collector_level(uint8_t level)
{
    // ROS 收球挡位：0=不吸，1=低速，2=中速，3=高速。
    switch(level)
    {
        case 0:
            collector_set_pwm(0);
            break;
        case 1:
            collector_set_pwm(30);
            break;
        case 2:
            collector_set_pwm(60);
            break;
        case 3:
            collector_set_pwm(90);
            break;
        default:
            break;
    }
}
static void float_to_be(float value, uint8_t *buf)
{
    uint32_t raw = 0;
    memcpy(&raw, &value, sizeof(raw));

    buf[0] = raw >> 24;
    buf[1] = raw >> 16;
    buf[2] = raw >> 8;
    buf[3] = raw;
}
static void data_transition(void){
    // uint8_t stop_flag_temp = 0;     // 速度停止标志，随上传帧回传给 ROS。

    send_data.sensor_str.frame_header = FRAME_HEADER;
    send_data.sensor_str.frame_tail = FRAME_TAIL;

    // // 加速度
    send_data.sensor_str.imu_acc_x = _imu.accel[0];    
    send_data.sensor_str.imu_acc_y = _imu.accel[1];
    send_data.sensor_str.imu_acc_z = _imu.accel[2];
    // // 角速度
    send_data.sensor_str.imu_gyro_x = _imu.gyro[0];
    send_data.sensor_str.imu_gyro_y = _imu.gyro[1];
    send_data.sensor_str.imu_gyro_z = _imu.gyro[2];
    send_data.sensor_str.left_v = chassis.motor1_pid[MOTOR_LEFT_REAR].actual;
    send_data.sensor_str.right_v = chassis.motor1_pid[MOTOR_RIGHT_REAR].actual;

    // 按协议写入发送缓冲区
    send_data.buffer[0] = send_data.sensor_str.frame_header;
    // send_data.buffer[1] = stop_flag_temp;

    float_to_be(_imu.accel[0], &send_data.buffer[1]);
    float_to_be(_imu.accel[1], &send_data.buffer[5]);
    float_to_be(_imu.accel[2], &send_data.buffer[9]);

    float_to_be(_imu.gyro[0], &send_data.buffer[13]);
    float_to_be(_imu.gyro[1], &send_data.buffer[17]);
    float_to_be(_imu.gyro[2], &send_data.buffer[21]);

    float_to_be(chassis.motor1_pid[MOTOR_LEFT_REAR].actual, &send_data.buffer[25]);
    float_to_be(chassis.motor1_pid[MOTOR_RIGHT_REAR].actual, &send_data.buffer[29]);
    send_data.buffer[33] = send_data.sensor_str.frame_tail;
}
static float ros_float_be_transition(uint8_t *buf)
{
    uint32_t raw = 0;

    raw |= ((uint32_t)buf[0] << 24);
    raw |= ((uint32_t)buf[1] << 16);
    raw |= ((uint32_t)buf[2] << 8);
    raw |= ((uint32_t)buf[3]);

    float value = 0.0f;
    memcpy(&value, &raw, sizeof(value));

    return value;
}
/**
 * @brief ROS 下发控制帧处理
 * @note 格式：0x7B + AutoRecharge + Security + lerf_w(rad/s) + right_w(rad/s) + collector + xor + 0x7D
 */
static void ros_comm_recv_proc(void){
		uint8_t ros_rx_debug_calc_checksum = 0;
    ros_rx_debug_calc_checksum = check_sum(12, 0);

    if(recv_data.buffer[0] != FRAME_HEADER) {
        return ;
    }
    if(recv_data.buffer[13] != FRAME_TAIL) {
        return ;
    }
    if(recv_data.buffer[12] != ros_rx_debug_calc_checksum) {
        return ;
    }



    // AutoRecharge 与 Security 标志暂时留白，不参与电机控制。
    uint8_t auto_recharge_flag = recv_data.buffer[1];
    uint8_t security_flag = recv_data.buffer[2];
    (void)auto_recharge_flag;
    (void)security_flag;

    if (chassis_control_source != CHASSIS_CONTROL_SOURCE_ROS) {
        return;
    }

    left_w_target  = ros_float_be_transition(&recv_data.buffer[3]);
    right_w_target = ros_float_be_transition(&recv_data.buffer[7]);
    chassis.motor1_pid[MOTOR_LEFT_REAR].target = left_w_target;
    chassis.motor1_pid[MOTOR_RIGHT_REAR].target = right_w_target;

    ros_set_collector_level(recv_data.buffer[11]);
}

/**
 * @brief ROS 通信初始化
 */
static void ros_comm_init(void){
    s_ros_uart_idle_sem = xSemaphoreCreateBinary();
    // 配置串口 + DMA + IDLE 接收流程。
    __HAL_UART_ENABLE_IT(&huart4, UART_IT_IDLE); // 手动使能空闲中断
    (void)_uart_recv_func(ros_uart4_rx_dma_buf, RECEIVE_SIZE);
}

#define BYTE0(dwTemp)       (*(char *)(&dwTemp))    
#define BYTE1(dwTemp)       (*((char *)(&dwTemp) + 1))    
#define BYTE2(dwTemp)       (*((char *)(&dwTemp) + 2))
#define BYTE3(dwTemp)       (*((char *)(&dwTemp) + 3))
static uint8_t SendBuff[100];
void Anonymous(float date1,float date2,float date3,float date4,float date5,float date6)
{
	uint8_t cnt=0;
	SendBuff[cnt++]=0xAA;//鍖垮悕涓婁綅鏈虹殑甯уご
	SendBuff[cnt++]=0xFF;//鍚戞墍鏈変笅浣嶆満骞挎挱
	SendBuff[cnt++]=0xF1;//鍖垮悕涓婁綅鏈轰腑鐢ㄧ殑F1鍔熻兘鐮?
	SendBuff[cnt++]=24;//鏁版嵁闀垮害(byte)
	
	SendBuff[cnt++]=BYTE0(date1);
	SendBuff[cnt++]=BYTE1(date1);//鍙戦€乨ate1 灏忕瀛樺偍(鍙兘)
	SendBuff[cnt++]=BYTE2(date1);
	SendBuff[cnt++]=BYTE3(date1);
	
	SendBuff[cnt++]=BYTE0(date2);
	SendBuff[cnt++]=BYTE1(date2);
	SendBuff[cnt++]=BYTE2(date2);
	SendBuff[cnt++]=BYTE3(date2);
	
	SendBuff[cnt++]=BYTE0(date3);
	SendBuff[cnt++]=BYTE1(date3);
	SendBuff[cnt++]=BYTE2(date3);
	SendBuff[cnt++]=BYTE3(date3);
	
	SendBuff[cnt++]=BYTE0(date4);                  
	SendBuff[cnt++]=BYTE1(date4);
	SendBuff[cnt++]=BYTE2(date4);
	SendBuff[cnt++]=BYTE3(date4);
	
	SendBuff[cnt++]=BYTE0(date5);
	SendBuff[cnt++]=BYTE1(date5);
	SendBuff[cnt++]=BYTE2(date5);
	SendBuff[cnt++]=BYTE3(date5);
	
	SendBuff[cnt++]=BYTE0(date6);
	SendBuff[cnt++]=BYTE1(date6);
	SendBuff[cnt++]=BYTE2(date6);
	SendBuff[cnt++]=BYTE3(date6);
	
	uint8_t sc=0;
	uint8_t ac=0;
	for(uint8_t i=0;i<SendBuff[3]+4;i++)//鍖垮悕涓婁綅鏈虹殑鏍￠獙璁捐
	{
		sc+=SendBuff[i];
		ac+=sc;
	}
	SendBuff[cnt++]=sc;//鍙戦€佹牎楠屼綅
	SendBuff[cnt++]=ac;
	usart4_dma_send(SendBuff, cnt);

}	
/**
 * @note 2Hz 周期任务
 */
void ros_comm_task(void const *argument){
    ros_comm_init();
    while(1){
		if (s_ros_uart_idle_sem != NULL &&xSemaphoreTake(s_ros_uart_idle_sem, pdMS_TO_TICKS(ROS_COMM_RX_WAIT_MS)) == pdTRUE) {

			if(ros_uart4_rx_frame_ready){
                taskENTER_CRITICAL();
                memcpy(recv_data.buffer, ros_uart4_rx_frame_buf, RECEIVE_SIZE);
                ros_uart4_rx_frame_ready = 0;
                taskEXIT_CRITICAL();
				ros_comm_recv_proc();
			} else {
			}
		} else {
			// chassis.vx = 0.0f;
			// chassis.vy = 0.0f;
			// chassis.vz = 0.0f;
            // chassis.motor1_pid[MOTOR_LEFT_REAR].target = 0;
            // chassis.motor1_pid[MOTOR_RIGHT_REAR].target = 0;
		}
		
				data_transition();
        if (!uart4_tx_busy)
        {
            usart4_dma_send(send_data.buffer, TRANSMIT_SIZE);
//            Anonymous(chassis.motor1_pid[0].target,chassis.motor1_pid[1].target,chassis.motor1_pid[0].actual,chassis.motor1_pid[1].actual,0,0);
        }	
		osDelay(2);
    }
}
