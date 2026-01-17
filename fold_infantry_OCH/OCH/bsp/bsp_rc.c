#include "bsp_rc.h"
#include "main.h"
int ppp=0;
//遥控器串口初始化
void RC_init(UART_HandleTypeDef *huart,uint8_t *rx1_buf, uint8_t *rx2_buf, uint32_t dma_buf_num)
{ppp++;

		huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;

		huart->RxXferSize    = dma_buf_num ;

		//enable the DMA transfer for the receiver and tramsmit request
		//使能DMA串口接受
		SET_BIT(huart->Instance->CR3,USART_CR3_DMAR);

			//enalbe idle interrupt
			//使能空闲中断
	 __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); 
			
		do{
				__HAL_DMA_DISABLE(huart->hdmarx);
		}while(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);

		/* Configure the source memory Buffer address  */
		
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->PAR = (uint32_t)&huart->Instance->RDR;

		/* Configure the destination memory Buffer address */
		//memory buffer 1    
		//内存缓冲区1
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M0AR = (uint32_t)rx1_buf;

		/* Configure DMA Stream destination address */
		//memory buffer 2
		//内存缓冲区2
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->M1AR = (uint32_t)rx2_buf;

		/* Configure the length of data to be transferred from source to destination */
		//data length
		//数据长度
		((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR = dma_buf_num;

		/* Enable double memory buffer */
		//使能双缓冲区
		SET_BIT(((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR, DMA_SxCR_DBM);

		/* Enable DMA */
		//使能DMA
		__HAL_DMA_ENABLE(huart->hdmarx);	
	

}












