#include "bsp_can.h"


/**
************************************************************************
* @brief:      	bsp_can_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN 使能
************************************************************************
**/
int ffffi = 0;
void bsp_can_init(void)
{
		ffffi++;
		FDCAN_FilterTypeDef FDCAN1_FilterConfig;
		
		FDCAN1_FilterConfig.IdType = FDCAN_STANDARD_ID; // 过滤ID类型选择 标准ID
		FDCAN1_FilterConfig.FilterIndex = 0;           //当前FDCAN过滤器编号，可以设置多个过滤器过滤不同的ID 依次类推0、1、2....
		FDCAN1_FilterConfig.FilterType = FDCAN_FILTER_MASK; //过滤器Mask模式 关乎到下面ID1、ID2的配置
		FDCAN1_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;//选择哪个FIFO区接收，根据CubeMX的配置来，FIFO1就改成FDCAN_FILTER_TO_RXFIFO1
		FDCAN1_FilterConfig.FilterID1 = 0x00000000; // 这个都行，只要ID2配置0x00000000就不会过滤调任何ID
		FDCAN1_FilterConfig.FilterID2 = 0x00000000; //理由如上
		
		HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_FilterConfig); //将上述配置到CAN1
			
		HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE); //开启CAN1的全局过滤，就是开启过滤器
	 
		HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);//打开FIFO0区的新数据接收中断
		
		HAL_FDCAN_Start(&hfdcan1);//使能CAN1
		
		
		FDCAN_FilterTypeDef FDCAN2_FilterConfig;
		
		FDCAN2_FilterConfig.IdType = FDCAN_STANDARD_ID;
		FDCAN2_FilterConfig.FilterIndex = 0;
		FDCAN2_FilterConfig.FilterType = FDCAN_FILTER_MASK;
		FDCAN2_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
		FDCAN2_FilterConfig.FilterID1 = 0x00000000; 
		FDCAN2_FilterConfig.FilterID2 = 0x00000000; 
		
		HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN2_FilterConfig);

		HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

		HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);

	//  HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan2,14,14);//设置补偿时间 参数2和参数3都为TimeSeg1的值 配置成经典can不用开启这行

		HAL_FDCAN_Start(&hfdcan2);
		
		
		FDCAN_FilterTypeDef FDCAN3_FilterConfig;
		
		FDCAN3_FilterConfig.IdType = FDCAN_STANDARD_ID;
		FDCAN3_FilterConfig.FilterIndex = 0;
		FDCAN3_FilterConfig.FilterType = FDCAN_FILTER_MASK;
		FDCAN3_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
		FDCAN3_FilterConfig.FilterID1 = 0x00000000; 
		FDCAN3_FilterConfig.FilterID2 = 0x00000000; 
		
		HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN3_FilterConfig);

		HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

		HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

		HAL_FDCAN_Start(&hfdcan3);
}




void set_motor_current( FDCAN_HandleTypeDef *hfdcan,uint32_t id_range, int16_t v1, int16_t v2, int16_t v3, int16_t v4 )
{
	
	
	  FDCAN_TxHeaderTypeDef tx_header;
		uint8_t             tx_data[8];
		
	  tx_header.Identifier  = id_range;
	  tx_header.IdType      = FDCAN_STANDARD_ID;
	  tx_header.TxFrameType = FDCAN_DATA_FRAME;
	  tx_header.DataLength  = 8;
		
		tx_data[0] = (v1>>8)&0xff;
    tx_data[1] =    (v1)&0xff;
    tx_data[2] = (v2>>8)&0xff;
		tx_data[3] =    (v2)&0xff;
		tx_data[4] = (v3>>8)&0xff;
		tx_data[5] =    (v3)&0xff;
		tx_data[6] = (v4>>8)&0xff;
		tx_data[7] =    (v4)&0xff;
	
	
    tx_header.ErrorStateIndicator=FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch=FDCAN_BRS_ON;
    tx_header.FDFormat=FDCAN_FD_CAN;
    tx_header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker=0;

	  HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
			
}








