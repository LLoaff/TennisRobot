#include "usart2_dma_comm.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "semphr.h"
#include "cmsis_os.h"
#include <string.h>


	

uint8_t frame[11];
static uint8_t index = 0;
static uint8_t usart2_rx_buf[USART2_RX_DMA_BUF_SIZE];
static uint16_t usart2_rx_last_pos = 0;
static uint8_t usart2_tx_buf[USART2_TX_BUF_SIZE];

static volatile uint16_t usart2_rx_len = 0;
static SemaphoreHandle_t usart2_rx_sem = NULL;
static volatile uint8_t usart2_tx_busy = 0;
imu_data_t _imu;


void usart2_dma_comm_init(void)
{
    usart2_rx_sem = xSemaphoreCreateBinary();

    HAL_UART_Receive_DMA(&huart2, usart2_rx_buf, USART2_RX_DMA_BUF_SIZE);
}


void WitParseByte(uint8_t data);
void usart2_dma_comm_task(void const *argument)
{
    usart2_dma_comm_init();

    while (1)
    {
            xSemaphoreTake(usart2_rx_sem, pdMS_TO_TICKS(2));
            uint16_t pos = USART2_RX_DMA_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart2.hdmarx);
            if (pos >= USART2_RX_DMA_BUF_SIZE)
            {
                pos = 0;
            }

            if (pos != usart2_rx_last_pos)
            {
                if (pos > usart2_rx_last_pos)
                {
                    for (uint16_t i = usart2_rx_last_pos; i < pos; i++)
                    {
                        WitParseByte(usart2_rx_buf[i]);
                    }
                }
                else
                {
                    for (uint16_t i = usart2_rx_last_pos; i < USART2_RX_DMA_BUF_SIZE; i++)
                    {
                        WitParseByte(usart2_rx_buf[i]);
                    }

                    for (uint16_t i = 0; i < pos; i++)
                    {
                        WitParseByte(usart2_rx_buf[i]);
                    }
                }

                usart2_rx_last_pos = pos;
            }
            
        }
    
}

uint8_t usart2_dma_send(uint8_t *data, uint16_t len)
{
    if (len == 0 || len > USART2_TX_BUF_SIZE) {
        return 0;
    }

    if (usart2_tx_busy) {
        return 0;
    }

    usart2_tx_busy = 1;

    if (HAL_UART_Transmit_DMA(&huart2, data, len) != HAL_OK) {
        usart2_tx_busy = 0;
        return 0;
    }

    return 1;
}

void usart2_dma_rx_cplt_callback(void)
{

    if (usart2_rx_sem != NULL)
    {
        BaseType_t hp = pdFALSE;
        xSemaphoreGiveFromISR(usart2_rx_sem, &hp);
        portYIELD_FROM_ISR(hp);
    }
}

void usart2_dma_tx_cplt_callback(void)
{
    usart2_tx_busy = 0;
}

void WitParseByte(uint8_t data)
{
    if (index == 0)
    {
        if (data == 0x55)
        {
            frame[index++] = data;
        }
        return;
    }

    if (index == 1)
    {
        if (data == 0x51 || data == 0x52)
        {
            frame[index++] = data;
        }
        else
        {
            index = 0;
        }
        return;
    }

    frame[index++] = data;

    if (index >= 11)
    {
        index = 0;

        uint8_t sum = 0;
        for (uint8_t i = 0; i < 10; i++)
        {
            sum += frame[i];
        }

        if (sum != frame[10])
        {
            return;
        }

        if (frame[1] == 0x51)
        {
            // 解析加速度
            int16_t tmp = 0;
            tmp = (int16_t)(((uint16_t)frame[3]<<8)|frame[2]);
            _imu.accel[0] = (float)tmp/32768*16*9.81;
            tmp = (int16_t)(((uint16_t)frame[5]<<8)|frame[4]);
            _imu.accel[1] = (float)tmp/32768*16*9.81;
            tmp = (int16_t)(((uint16_t)frame[7]<<8)|frame[6]);
            _imu.accel[2] = (float)tmp/32768*16*9.81;
        }
        else if (frame[1] == 0x52)
        {
            // 解析角速度
            int16_t tmp = 0;
            tmp = (int16_t)(((uint16_t)frame[3]<<8)|frame[2]);
            _imu.gyro[0] = (float)tmp/32768*2000* 0.01745329252f;
            tmp = (int16_t)(((uint16_t)frame[5]<<8)|frame[4]);
            _imu.gyro[1] = (float)tmp/32768*2000* 0.01745329252f;
            tmp = (int16_t)(((uint16_t)frame[7]<<8)|frame[6]);
            _imu.gyro[2] = (float)tmp/32768*2000* 0.01745329252f;
        }
    }
}


