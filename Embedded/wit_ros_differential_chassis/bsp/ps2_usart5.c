/*
 * PS2 手柄接收与解析模块。
 * 硬件链路：PS2 接收模块通过 UART5 上报文本帧，UART5_TX=PC12，UART5_RX=PD2。
 * 数据格式示例：
 * "HUB0_Joystick data: x01 x80 x80 x80 x80 x00 x00 x00\n"
 */
#include "ps2_usart.h"
#include "usart.h"
#include "stm32f1xx_hal.h"
#include "calc_fun.h"
#include "stdio.h"
#include "string.h"
#include "chassis_task.h"
#include "com_debug.h"
#include "usart2_dma_comm.h"
#include "ros_comm_task.h"
uint8_t rx_data;
uint8_t uart5_rx_buf[RX_BUF_SIZE];
static uint8_t uart5_work_buf[RX_BUF_SIZE];
uint16_t uart5_rx_cnt = 0;
uint8_t uart5_rx_finish = 0;  // 一帧 PS2 文本数据接收完成标志。

PS2_HandleTypeDef ps2 = {0};
extern Chassis_TypeDef chassis;
uint8_t remote_stopped_flag = 0;       // 1=手柄无有效输入超过 100ms，PS2 控制源下会触发停车。
static uint32_t last_nonzero_tick = 0; // 最近一次收到有效手柄输入的系统 tick。

void usart_rx_init(void)
{
    HAL_UART_Receive_IT(&huart5, &rx_data, 1);
}

void Uart5_SendByte(uint8_t Byte)
{
    while(huart5.gState != HAL_UART_STATE_READY);
    HAL_UART_Transmit(&huart5, &Byte, 1, 10);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == UART5)
    {
        if(uart5_rx_finish == 0)
        {
            if(uart5_rx_cnt < RX_BUF_SIZE - 1)
            {
                uart5_work_buf[uart5_rx_cnt++] = rx_data;
            }

            // 以换行符作为一帧结束；超过 64 字节也强制收帧，避免异常数据长期占用缓冲。
            if(rx_data == '\n' || uart5_rx_cnt >= 64)
            {
                uart5_work_buf[uart5_rx_cnt] = '\0';
                memcpy(uart5_rx_buf, uart5_work_buf, uart5_rx_cnt + 1);
                uart5_rx_finish = 1;
                uart5_rx_cnt = 0;
            }
        }
        else if(rx_data == '\n')
        {
            // 上一帧尚未被 chassis_task 消费时，丢弃当前帧并重新计数。
            uart5_rx_cnt = 0;
        }

        HAL_UART_Receive_IT(&huart5, &rx_data, 1);
    }
    else if (huart->Instance == USART2)
    {
        // 收满 11 字节了
        usart2_dma_rx_cplt_callback();
    }

}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2)
    {
        usart2_dma_tx_cplt_callback();
    }
    else if (huart->Instance == UART4)
    {
        ros_uart4_tx_cplt_callback();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4)
    {
        ros_comm_uart4_error_callback();
    }
    else if (huart->Instance == UART5)
    {
        HAL_UART_Receive_IT(&huart5, &rx_data, 1);
    }
}

#define PS2_MAP     128

int map_joystick(int x)
{
    // 原始 0~255 映射到 -128~127；后续由 deadzone 去掉中位抖动。
    float val = (x - PS2_MAP);
    return (int)val;
}

int joystick_deadzone(int val)
{
    if (abs_int(val) < 5)
        return 0;
    return val;
}

uint8_t data_flag = 0;
void ps2_parse_data(uint8_t *str)
{
    unsigned int x1, x2, x3, x4, x5, x6, x7, x8;

    int res = sscanf((char*)str, "HUB0_Joystick data: x%02X x%02X x%02X x%02X x%02X x%02X x%02X x%02X",
                    &x1, &x2, &x3, &x4, &x5, &x6, &x7, &x8);

    if(res == 8)
    {
        ps2.frame_id = x1;
        data_flag = (ps2.frame_id == 0x01 || ps2.frame_id == 0x02) ? 1 : 0;

        // 0x01 帧包含左右摇杆完整数据；0x02 帧只更新右摇杆，避免覆盖左摇杆保持值。
        if(ps2.frame_id == 0x01)
        {
            ps2.rx = joystick_deadzone(map_joystick(x2));
            ps2.ry = joystick_deadzone(map_joystick(x3));
            ps2.lx = joystick_deadzone(map_joystick(x4));
            ps2.ly = joystick_deadzone(map_joystick(x5));
        }
        else if(ps2.frame_id == 0x02)
        {
            ps2.rx = joystick_deadzone(map_joystick(x2));
            ps2.ry = joystick_deadzone(map_joystick(x3));
        }

        ps2.left_key = 0;
        ps2.right_key = 0;
        ps2.top_key = 0;
        ps2.select = 0;

        if(ps2.frame_id == 0x01 || ps2.frame_id == 0x02)
        {
            switch(x5)
            {
                case KEY_UP:
                    ps2.left_key = 1;
                    break;
                case KEY_DOWN:
                    ps2.left_key = 2;
                    break;
                default:
                    break;
            }

            switch(x4)
            {
                case KEY_LEFT:
                    ps2.left_key = 3;
                    break;
                case KEY_RIGHT:
                    ps2.left_key = 4;
                    break;
                default:
                    break;
            }

            switch(x6)
            {
                case KEY_Y:
                    ps2.right_key = 1;
                    break;
                case KEY_A:
                    ps2.right_key = 2;
                    break;
                case KEY_X:
                    ps2.right_key = 3;
                    break;
                case KEY_B:
                    ps2.right_key = 4;
                    break;
                default:
                    ps2.right_key = 0;
                    break;
            }

            switch(x7)
            {
                case KEY_L1:
                    ps2.top_key = 1;
                    break;
                case KEY_L2:
                    ps2.top_key = 2;
                    break;
                case KEY_R1:
                    ps2.top_key = 3;
                    break;
                case KEY_R2:
                    ps2.top_key = 4;
                    break;
                case KEY_SELECTION:
                    ps2.select = 1;
                    break;
                default:
                    ps2.select = 0;
                    ps2.top_key = 0;
                    break;
            }
        }

        // 手柄安全超时：所有输入回零超过 100ms 后置 stopped 标志。
        int is_all_zero = (ps2.lx == 0 && ps2.ly == 0 &&
                           ps2.rx == 0 && ps2.ry == 0 &&
                           ps2.left_key == 0 && ps2.right_key == 0 &&
                           ps2.top_key == 0 && ps2.select == 0);

        uint32_t now = HAL_GetTick();

        if (!is_all_zero) {
            remote_stopped_flag = 0;
            last_nonzero_tick = now;
        } else {
            if ((now - last_nonzero_tick) >= 100) {
                remote_stopped_flag = 1;
            }
        }

#if DEBUG_TEST == 5
//      printf("PARSE: frame:%02X | LX:%d LY:%d | left:%d | right:%d | top:%d | select:%d\r\n",
//             ps2.frame_id, ps2.lx, ps2.ly,
//             ps2.left_key, ps2.right_key, ps2.top_key, ps2.select);
#endif
    }
}
