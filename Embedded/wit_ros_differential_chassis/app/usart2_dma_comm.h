#ifndef __USART2_DMA_COMM_H
#define __USART2_DMA_COMM_H

#include <stdint.h>

#define USART2_RX_DMA_BUF_SIZE 256
#define USART2_TX_BUF_SIZE 128
#define HEAD     0x55
#define ACCHEAD  0x51
#define GYROHEAD 0x52

typedef struct {
    float accel[3];
    float gyro[3];
    // float mag[3];
    // float angle[3];
} imu_data_t;
extern imu_data_t _imu;
void usart2_dma_comm_init(void);
void usart2_dma_comm_task(void const *argument);
uint8_t usart2_dma_send(uint8_t *data, uint16_t len);

void usart2_dma_rx_cplt_callback(void);
void usart2_dma_tx_cplt_callback(void);
#endif

