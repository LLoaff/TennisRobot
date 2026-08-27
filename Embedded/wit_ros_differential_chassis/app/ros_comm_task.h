#ifndef  __ROS_COMM_TASK_H
#define  __ROS_COMM_TASK_H

#include <stdint.h>

#define FRAME_HEADER      0X7B
#define FRAME_TAIL        0X7D
#define TRANSMIT_SIZE   34
#define RECEIVE_SIZE    14
//          35
// 旧回传帧：24 字节，byte0=帧头，byte22=XOR，byte23=帧尾。
typedef struct {
    uint8_t buffer[TRANSMIT_SIZE];
    struct _sensor_str {
        uint8_t frame_header;
        float imu_acc_x;
        float imu_acc_y;
        float imu_acc_z;
        float imu_gyro_x;
        float imu_gyro_y;
        float imu_gyro_z;
        float left_v;
        float right_v;
        uint8_t frame_tail;
    }sensor_str;
}trans_data_t;

// 新控制帧：14 字节，byte12=byte0~byte11 XOR，byte13=帧尾。
typedef struct {
    uint8_t buffer[RECEIVE_SIZE];
    struct _control_str {
        uint8_t frame_header;
        uint8_t auto_recharge_flag;
        uint8_t security_flag;
        float linear_x;
        float angular_z;
        uint8_t collector_level;
        uint8_t check_sum;
        uint8_t frame_tail;
    }control_str;
}recv_data_t;

void ros_comm_recv_idle_cb(void);
void ros_comm_task(void const *argument);
void ros_comm_uart4_error_callback(void);

// ROS 串口调试观测变量，后续稳定后可按调试需求保留或删除。
extern volatile uint32_t ros_rx_debug_valid_count;
extern volatile uint32_t ros_rx_debug_idle_count;
extern volatile uint32_t ros_rx_debug_task_wakeup_count;
extern volatile uint32_t ros_rx_debug_parse_count;
extern volatile uint8_t ros_rx_debug_last_recv_size;
extern volatile uint8_t ros_rx_debug_fail_reason;
extern volatile uint8_t ros_rx_debug_calc_checksum;
extern volatile uint8_t ros_rx_debug_last_frame[RECEIVE_SIZE];
extern volatile uint8_t ros_rx_debug_auto_recharge_flag;
extern volatile uint8_t ros_rx_debug_security_flag;
extern volatile uint8_t ros_rx_debug_collector_level;
extern volatile uint8_t ros_rx_debug_checksum;
extern volatile float ros_rx_debug_linear_x;
extern volatile float ros_rx_debug_angular_z;
void ros_uart4_tx_cplt_callback(void);
#endif
