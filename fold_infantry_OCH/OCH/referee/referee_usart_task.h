
#ifndef REFEREE_USART_TASK_H
#define REFEREE_USART_TASK_H
#include "main.h"
#include "fifo.h"
#include "protocol.h"

#define USART_RX_BUF_LENGHT     512
#define REFEREE_FIFO_BUF_LENGTH 1024

extern uint8_t referee_buf[2][REFEREE_FIFO_BUF_LENGTH];

extern fifo_s_t referee_fifo;
extern uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
extern unpack_data_t referee_unpack_obj;

/**
  * @brief          referee task
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
/**
  * @brief          裁判系统任务
  * @param[in]      pvParameters: NULL
  * @retval         none
  */
void REFEREE_Task(void const *pvParameters);
// void USER_USART1_RxHandler(UART_HandleTypeDef *huart,uint16_t Size);
 void USER_USART7_RxHandler(UART_HandleTypeDef *huart);
#endif
