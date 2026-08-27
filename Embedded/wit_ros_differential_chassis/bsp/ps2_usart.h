#ifndef __PS2_USART_H
#define __PS2_USART_H

#include "stdint.h"

#define RX_BUF_SIZE 128

// PS2 文本帧中的按键原始值。x4/x5 也会同时作为左摇杆原始数据参与解析。
#define KEY_MID       0x0F
#define KEY_UP        0x00
#define KEY_DOWN      0xFF
#define KEY_LEFT      0x00
#define KEY_RIGHT     0xFF

// 右侧功能键，当前用于收球电机挡位：X=0，Y=30，B=60，A=90。
#define KEY_Y         0x1F
#define KEY_A         0x4F
#define KEY_X         0x8F
#define KEY_B         0x2F

// 肩键和 SELECT，当前只解析保存，底盘控制逻辑暂未使用。
#define KEY_L1        0x01
#define KEY_L2        0x04
#define KEY_R1        0x02
#define KEY_R2        0x08
#define KEY_SELECTION 0x10

// PS2 手柄解析后的状态结构体。摇杆值已经转换为以 0 为中位的有符号量。
typedef struct
{
    uint8_t frame_id;      // 帧类型：0x01=完整摇杆/按键帧，0x02=右摇杆补充帧。
    int16_t rx;            // 右摇杆 X，死区处理后中位为 0。
    int16_t ry;            // 右摇杆 Y，死区处理后中位为 0。
    int16_t lx;            // 左摇杆 X，底盘转向输入。
    int16_t ly;            // 左摇杆 Y，底盘前进/后退输入。

    uint8_t left_key;      // 左侧方向键：0=无，1=上，2=下，3=左，4=右。
    uint8_t right_key;     // 右侧功能键：0=无，1=Y，2=A，3=X，4=B。
    uint8_t top_key;       // 肩键：0=无，1=L1，2=L2，3=R1，4=R2。
    uint8_t select  :1;    // SELECT 键状态。
} PS2_HandleTypeDef;

extern uint8_t uart5_rx_finish;
extern uint8_t uart5_rx_buf[RX_BUF_SIZE];
extern PS2_HandleTypeDef ps2;
extern uint8_t data_flag;
extern uint8_t remote_stopped_flag;

void usart_rx_init(void);
void ps2_parse_data(uint8_t *str);

#endif
