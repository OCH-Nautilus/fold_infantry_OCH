
#ifndef BSP_RC_H
#define BSP_RC_H
#include "struct_typedef.h"
#include "usart.h"

extern void RC_init(UART_HandleTypeDef *huart,uint8_t *rx1_buf, uint8_t *rx2_buf, uint32_t dma_buf_num);

#endif
