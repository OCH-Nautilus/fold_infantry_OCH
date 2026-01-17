/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       referee_usart_task.c/h
  * @brief      RM referee system data solve. RM裁判系统数据处理
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Nov-11-2019     RM              1. done
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */
#include "referee_usart_task.h"
#include "main.h"

#include "bsp_usart.h"

#include "CRC8_CRC16.h"
#include "fifo.h"
#include "protocol.h"
#include "referee.h"
#include "usart.h"

#include "cmsis_os.h"


/**
  * @brief          single byte upacked 
  * @param[in]      void
  * @retval         none
  */
/**
  * @brief          单字节解包
  * @param[in]      void
  * @retval         none
  */
static void referee_unpack_fifo_data(void);

 
extern UART_HandleTypeDef huart7;

uint8_t referee_buf[2][REFEREE_FIFO_BUF_LENGTH];

fifo_s_t referee_fifo;
uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];
unpack_data_t referee_unpack_obj;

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
int q=0;
void REFEREE_Task(void const *pvParameters)
{
	q++;
	init_referee_struct_data();
	
	fifo_s_init(&referee_fifo, referee_fifo_buf, REFEREE_FIFO_BUF_LENGTH);
	
	Referee_init(&huart7, referee_buf[0], referee_buf[1], USART_RX_BUF_LENGHT);
	
	while (1)
	{
	
		referee_unpack_fifo_data();
		
		vTaskDelay(1);
		
	}
}


/**
  * @brief          single byte upacked 
  * @param[in]      void
  * @retval         none
  */
/**
  * @brief          单字节解包
  * @param[in]      void
  * @retval         none
  */
void referee_unpack_fifo_data(void)
{
  uint8_t byte = 0;
  uint8_t sof = HEADER_SOF;
  unpack_data_t *p_obj = &referee_unpack_obj;

  while ( fifo_s_used(&referee_fifo) )
  {
    byte = fifo_s_get(&referee_fifo);
    switch(p_obj->unpack_step)
    {
      case STEP_HEADER_SOF:
      {
        if(byte == sof)
        {
          p_obj->unpack_step = STEP_LENGTH_LOW;
          p_obj->protocol_packet[p_obj->index++] = byte;
		
        }
        else
        {
          p_obj->index = 0;
        }
      }break;
      
      case STEP_LENGTH_LOW:
      {
        p_obj->data_len = byte;
        p_obj->protocol_packet[p_obj->index++] = byte;
        p_obj->unpack_step = STEP_LENGTH_HIGH;
      }break;
      
      case STEP_LENGTH_HIGH:
      {
        p_obj->data_len |= (byte << 8);
        p_obj->protocol_packet[p_obj->index++] = byte;

        if(p_obj->data_len < (REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN))
        {
          p_obj->unpack_step = STEP_FRAME_SEQ;
        }
        else
        {
          p_obj->unpack_step = STEP_HEADER_SOF;
          p_obj->index = 0;
        }
      }break;
      case STEP_FRAME_SEQ:
      {
        p_obj->protocol_packet[p_obj->index++] = byte;
        p_obj->unpack_step = STEP_HEADER_CRC8;
      }break;

      case STEP_HEADER_CRC8:
      {
        p_obj->protocol_packet[p_obj->index++] = byte;

        if (p_obj->index == REF_PROTOCOL_HEADER_SIZE)
        {
          if ( verify_CRC8_check_sum(p_obj->protocol_packet, REF_PROTOCOL_HEADER_SIZE) )
          {
            p_obj->unpack_step = STEP_DATA_CRC16;
          }
          else
          {
            p_obj->unpack_step = STEP_HEADER_SOF;
            p_obj->index = 0;
          }
        }
      }break;  
      
      case STEP_DATA_CRC16:
      {
        if (p_obj->index < (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
        {
           p_obj->protocol_packet[p_obj->index++] = byte;  
        }
        if (p_obj->index >= (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
        {
          p_obj->unpack_step = STEP_HEADER_SOF;
          p_obj->index = 0;

          if ( verify_CRC16_check_sum(p_obj->protocol_packet, REF_HEADER_CRC_CMDID_LEN + p_obj->data_len) )
          {
            referee_data_solve(p_obj->protocol_packet);
          }
        }
      }break;

      default:
      {
        p_obj->unpack_step = STEP_HEADER_SOF;
        p_obj->index = 0;
      }break;
    }
  }
}

/**
  * @brief  USER USART7 Reception Event Callback.(用于裁判系统串口中断 )
  * @param  huart UART handle   
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */
int gui =0;
void USER_USART7_RxHandler(UART_HandleTypeDef *huart)
{
	
	if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_PEFLAG(huart);

        static uint16_t this_time_rx_len = 0;

        if ((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_CT) == RESET)
        {
					/* Disable DMA */
		      //失效DMA
            __HAL_DMA_DISABLE(huart->hdmarx);
					
					/* Switch Memory 0 to Memory 1*/
          //设定缓冲区1
					(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) |= DMA_SxCR_CT;
					
					//get receive data length, length = set_data_length - remain_length
          //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = USART_RX_BUF_LENGHT - (((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR);
					
					/* Reset the receive count */
          //重新设定数据长度  
            __HAL_DMA_SET_COUNTER(huart->hdmarx, USART_RX_BUF_LENGHT);
            
					
					/* Enable DMA */
          //使能DMA
            __HAL_DMA_ENABLE(huart->hdmarx);
gui++;
						fifo_s_puts(&referee_fifo, (char*)referee_buf[0], this_time_rx_len);
						
//					
            
        }
        else
        {
					/* Disable DMA */
		      //失效DMA
            __HAL_DMA_DISABLE(huart->hdmarx);
					
					/* Switch Memory 1 to Memory 0*/
          //设定缓冲区0
					(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) &= ~(DMA_SxCR_CT);
					
					//get receive data length, length = set_data_length - remain_length
          //获取接收数据长度,长度 = 设定长度 - 剩余长度
            this_time_rx_len = USART_RX_BUF_LENGHT - (((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR);
					
					/* Reset the receive count */
          //重新设定数据长度 
            __HAL_DMA_SET_COUNTER(huart->hdmarx, USART_RX_BUF_LENGHT);
            
					/* Enable DMA */
          //使能DMA
            __HAL_DMA_ENABLE(huart->hdmarx);
					
            fifo_s_puts(&referee_fifo, (char*)referee_buf[1], this_time_rx_len);
					
        }
    }
}

