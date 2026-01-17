#include "CAN_receive.h"
#include "struct_typedef.h"
#include "fdcan.h"
#include "config.h"
SuperCAp_t SuperCAP;
moto_measure_t chassis_motor[4];//底盘四个电机
moto_measure_t trigger_motor;//拨弹盘电机
moto_measure_t frictiongear_l;
moto_measure_t frictiongear_r;

//云台电机

DM_motor_measure_t damiao_yaw;
DM_motor_measure_t big_pitch;
DM_motor_measure_t big_yaw;
DM_motor_measure_t damiao_pitch;

int ooo=0;
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
     
	    FDCAN_RxHeaderTypeDef rx_header;
      uint8_t             rx_data[8];
	if(hfdcan == &hfdcan1)      //fdcan1
	{
	    HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &rx_header, rx_data);   //receive can data
	ooo++;
			switch(rx_header.Identifier)
				{

				 	case 0x201:
						chassis_motor[FL].msg_cnt++ <= 50 ? get_moto_offset(&chassis_motor[FL], rx_data) : \
						encoder_data_handle(&chassis_motor[FL], rx_data);
						break;
					case 0x202:
						chassis_motor[FR].msg_cnt++ <= 50 ? get_moto_offset(&chassis_motor[FR], rx_data) : \
						encoder_data_handle(&chassis_motor[FR], rx_data);
						break;
					case 0x203:
						chassis_motor[RL].msg_cnt++ <= 50 ? get_moto_offset(&chassis_motor[RL], rx_data) : \
						encoder_data_handle(&chassis_motor[RL], rx_data);
						break;
					case 0x204:
						chassis_motor[RR].msg_cnt++ <= 50 ? get_moto_offset(&chassis_motor[RR], rx_data) : \
						encoder_data_handle(&chassis_motor[RR], rx_data);
						break;
			
				  case 0x01:
			    	get_DM4310_moto_measure(&big_yaw,rx_data);
			  	break;
				 default :
					 
				 break;
				
				
				}			
			}
	if(hfdcan == &hfdcan3)      //fdcan3
	{
	    HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &rx_header, rx_data);   //receive can data
	
			switch(rx_header.Identifier)
				{
					case 0x201:
						frictiongear_l.msg_cnt++ <= 50 ? get_moto_offset(&frictiongear_l, rx_data) : \
						encoder_data_handle(&frictiongear_l, rx_data);
						break;
					case 0x202:
						frictiongear_l.msg_cnt++ <= 50 ? get_moto_offset(&frictiongear_l, rx_data) : \
						encoder_data_handle(&frictiongear_l, rx_data);
						break;
					case 0x203:
						trigger_motor.msg_cnt++ <= 50 ? get_moto_offset(&trigger_motor, rx_data) : \
						encoder_data_handle(&trigger_motor, rx_data);
						break;
         	case 0x03:
					get_DM4310_moto_measure(&damiao_pitch,rx_data);
					break;
				}			
	}

	
}
int hug=0;
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
      hug++;
      uint8_t             rx_data[8];
	    FDCAN_RxHeaderTypeDef rx_header;
	if(hfdcan == &hfdcan2)      //fdcan2
	{
	    HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO1, &rx_header, rx_data);   //receive can data
			switch(rx_header.Identifier)
				{
					case 0x04:
					get_DM4310_moto_measure(&damiao_yaw,rx_data);
					break;

					
					case 0x02:
					get_DM4310_moto_measure(&big_pitch,rx_data);
					break;
	
					default :break;
					
				}		
			}	
}



/**
 * @description:  保存位置零点
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Save_DM4310_Pos_zero(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t		tx_data[8];
	// uint32_t	pTxMailbox;

	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;

	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFE;

	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
	// HAL_CAN_AddTxMessage( fdhcan, &tx_header, tx_data, &pTxMailbox); 
}

/**
 * @description: 使能DM4310电机
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Enable_DM4310_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t		tx_data[8];
	// uint32_t	pTxMailbox;
	
	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFC;

	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}

/**
 * @description: 失能DM4310电机
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Disable_DM4310_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t		tx_data[8];
	// uint32_t	pTxMailbox;
	
	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFD;

	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}
/**
 * @description: MIT 控制模式发送函数
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @param {float} _pos
 * @param {float} _vel
 * @param {float} _KP
 * @param {float} _KD
 * @param {float} _torq
 * @return {*}
 */
void MIT_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _pos, float _vel, float _KP, float _KD, float _torq)
{
	
	//避免参数过大电机进入保护模式
	if(_torq>=34)
		_torq = 34.0f;
	if(_torq<=-34)
		_torq = -34.0f;
	
    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
    pos_tmp = float_to_uint(_pos,  P_MIN,  P_MAX, 16);
    vel_tmp = float_to_uint(_vel,  V_MIN,  V_MAX, 12);
    kp_tmp  = float_to_uint(_KP,  KP_MIN, KP_MAX, 12);
    kd_tmp  = float_to_uint(_KD,  KD_MIN, KD_MAX, 12);
    tor_tmp = float_to_uint(_torq, T_MIN,  T_MAX, 12);

	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];


	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	
	
	tx_data[0] = (pos_tmp >> 8);
	tx_data[1] = pos_tmp;
	tx_data[2] = (vel_tmp >> 4);
	tx_data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	tx_data[4] = kp_tmp;
	tx_data[5] = (kd_tmp >> 4);
	tx_data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	tx_data[7] = tor_tmp;

	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}

/**
 * @description: 位置速度模式发送函数
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @param {float} _pos
 * @param {float} _vel
 * @return {*}
 */
void Pos_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _pos, float _vel)
{
    uint8_t *pbuf,*vbuf;
    pbuf=(uint8_t*)&_pos;
    vbuf=(uint8_t*)&_vel;

    FDCAN_TxHeaderTypeDef tx_header;
	  uint8_t             tx_data[8];


		tx_header.Identifier = id_range;
		tx_header.IdType = FDCAN_STANDARD_ID;
		tx_header.TxFrameType = FDCAN_DATA_FRAME;
		tx_header.DataLength = 8;

    tx_data[0] = *pbuf;
    tx_data[1] = *(pbuf+1);
    tx_data[2] = *(pbuf+2);
    tx_data[3] = *(pbuf+3);
    tx_data[4] = *vbuf;
    tx_data[5] = *(vbuf+1);
    tx_data[6] = *(vbuf+2);
    tx_data[7] = *(vbuf+3);

		tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
		tx_header.BitRateSwitch = FDCAN_BRS_ON;
		tx_header.FDFormat = FDCAN_FD_CAN;
		tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
		tx_header.MessageMarker = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}

/**
 * @description: 速度模式发送函数
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @param {float} _vel
 * @return {*}
 */
void Vel_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _vel)
{
    uint8_t *vbuf;
    vbuf=(uint8_t*)&_vel;

    FDCAN_TxHeaderTypeDef tx_header;
		uint8_t             tx_data[4];
		// uint32_t         	pTxMailbox;

    tx_header.Identifier = id_range;
		tx_header.IdType = FDCAN_STANDARD_ID;
		tx_header.TxFrameType = FDCAN_DATA_FRAME;
		tx_header.DataLength = 8;

    tx_data[0] = *vbuf;
    tx_data[1] = *(vbuf+1);
    tx_data[2] = *(vbuf+2);
    tx_data[3] = *(vbuf+3);

		tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
		tx_header.BitRateSwitch = FDCAN_BRS_ON;
		tx_header.FDFormat = FDCAN_FD_CAN;
		tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
		tx_header.MessageMarker = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}


/**
 * @brief 清除错误数据
 * @note  达妙科技电调,damiao
 */
void DMmotor_Clear_WrongID(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range)
{
		FDCAN_TxHeaderTypeDef tx_header;
		uint8_t             tx_data[8];

		tx_header.Identifier = id_range;
		tx_header.IdType = FDCAN_STANDARD_ID;
		tx_header.TxFrameType = FDCAN_DATA_FRAME;
		tx_header.DataLength = 8;
		
		tx_data[0] = 0xFF;
		tx_data[1] = 0xFF;
		tx_data[2] = 0xFF;
		tx_data[3] = 0xFF;
		tx_data[4] = 0xFF;
		tx_data[5] = 0xFF;
		tx_data[6] = 0xFF;
		tx_data[7] = 0xFB;
	
		tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
		tx_header.BitRateSwitch = FDCAN_BRS_ON;
		tx_header.FDFormat = FDCAN_FD_CAN;
		tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
		tx_header.MessageMarker = 0;
		
	  HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}	


static void get_moto_offset(moto_measure_t *ptr, uint8_t data[])
{
		ptr->ecd        = (uint16_t)(data[0] << 8 | data[1]);
		ptr->offset_ecd = ptr->ecd;
}

void encoder_data_handle(moto_measure_t *ptr, uint8_t data[])
{
		ptr->last_ecd      = ptr->ecd;
		ptr->ecd           = (uint16_t)(data[0] << 8 | data[1]);
		ptr->speed_rpm     = (int16_t)(data[2] << 8 | data[3]);
		ptr->given_current = (int16_t)(data[4] << 8 | data[5]);
		ptr->temperate     = data[6];

		if (ptr->ecd - ptr->last_ecd > 4096)
		{
			ptr->round_cnt--;
		}
		else if (ptr->ecd - ptr->last_ecd < -4096)
		{
			ptr->round_cnt++;
		}
		ptr->total_ecd = ptr->round_cnt * 8192 + ptr->ecd - ptr->offset_ecd;
		ptr->total_angle = ptr->total_ecd * 360 / 8192;
}



void get_DM4310_moto_measure(DM_motor_measure_t *ptr, uint8_t RXdata[8])
{
	  ptr->ERR = RXdata[0] >> 4;
    int p_int = (RXdata[1] << 8) | RXdata[2];
    int v_int = (RXdata[3] << 4) | (RXdata[4] >> 4);
    int t_int = ((RXdata[4] & 0xF) << 8) | RXdata[5];

	  ptr->POS_int = DM4310_P_to_POS(p_int);
    ptr->POS     = uint_to_float(p_int, P_MIN, P_MAX, 16); // (-12.5,12.5)
    ptr->Angle   = ptr->POS * 57.29577f;
    ptr->VEL     = uint_to_float(v_int, V_MIN, V_MAX, 12); // (-45.0,45.0)
    ptr->Torque  = uint_to_float(t_int, T_MIN, T_MAX, 12); // (-18.0,18.0)
    ptr->T_MOS   = RXdata[6];
    ptr->T_Rotor = RXdata[7];

		if(ptr->last_pos < -3 && ptr->POS > 3)
			ptr->round_cnt --;
		else if(ptr->last_pos > 3 && ptr->POS < -3)
			ptr->round_cnt ++;
		ptr->offset_pos = ptr->round_cnt * 0.1327408;  //2*(PI*4-P_MAX);
	//	ptr->total_POS = ptr->round_cnt * 3.1415927f + 
		ptr->last_pos = ptr->POS;
}
/**
 * @description: 
 * @param {int} x_int
 * @return {*}
 */
float DM4310_P_to_POS(int x_int)
{
	float P_out = ((float)x_int) / 10430.21904f - 3.1415927f;
	return P_out;
}
/**
 * @description: 整数等比例转换成浮点数据
 * @param {int} x_int
 * @param {float} x_min
 * @param {float} x_max
 * @param {int} bits
 * @return {*}
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

/**
 * @description: 浮点数据等比例转换成整数
 * @param {float} x
 * @param {float} x_min
 * @param {float} x_max
 * @param {int} bits
 * @return {*}
 */
int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;
    float offset = x_min;
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);
}


/**
 * @description:  海泰数据获取
 * @param HT_motor_measure_t
 * @param uint8_t data[8]
 * @return {*}
 */
void HT_Get_Motor_measure(HT_motor_measure_t *measure, uint8_t data[8])
{
	
	int p_int = (data[1] << 8) | data[2];   

  int v_int = (data[3] << 4) | (data[4] >> 4);
  int t_int = ((data[4] & 0xF) << 8) | data[5];
	
	  measure->msg_cnt++;
	  measure->id      = data[0];
	  measure->POS_int = p_int;
	  measure->POS     = uint_to_float(p_int, HT_P_MIN, HT_P_MAX, 16); // (-95.5,95.5)
//	  measure->POS     = uint_to_float(p_int, -3.141593f, 3.141593f, 16); // (-95.5,95.5)
    measure->Angle   = measure->POS * 57.29577f;
    measure->VEL     = uint_to_float(v_int, HT_V_MIN, HT_V_MAX, 12); // (-45.0,45.0)
    measure->Torque  = uint_to_float(t_int, HT_T_MIN, HT_T_MAX, 12); // (-18.0,18.0)
	
}


/**
 * @description: 海泰MIT 控制模式发送函数
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @param {float} _pos
 * @param {float} _vel
 * @param {float} _KP
 * @param {float} _KD
 * @param {float} _torq
 * @return {*}
 */
void HT_MIT_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _pos, float _vel, float _KP, float _KD, float _torq)
{
	
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t             tx_data[8];
	
	
	//避免参数过大电机进入保护模式
	if(_torq>18)
		_torq = 18.0f;
	if(_torq<-18)
		_torq = -18.0f;
	
	 uint16_t p, v, kp, kd, t;
	  p = float_to_uint(_pos,      HT_P_MIN,  HT_P_MAX,  16);            
    v = float_to_uint(_vel,      HT_V_MIN,  HT_V_MAX,  12);
    kp = float_to_uint(_KP,    HT_KP_MIN, HT_KP_MAX, 12);
    kd = float_to_uint(_KD,    HT_KD_MIN, HT_KD_MAX, 12);
    t = float_to_uint(_torq,      HT_T_MIN,  HT_T_MAX,  12);

	
	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;

	
	tx_data[0] = (p >> 8);
	tx_data[1] = p;
	tx_data[2] = (v >> 4);
	tx_data[3] = ((v&0xF)<<4)|(kp>>8);
	tx_data[4] = kp;
	tx_data[5] = (kd >> 4);
	tx_data[6] = ((kd&0xF)<<4)|(t>>8);
	tx_data[7] = t;
	
	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}	

/**
 * @description:  海泰电机保存位置零点
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Save_HT04_Pos_zero(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t		tx_data[8];
	// uint32_t	pTxMailbox;

	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;

	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFE;

	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;

    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}
/**
 * @description: 使能HT04电机
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Enable_HT04_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t		tx_data[8];
	// uint32_t	pTxMailbox;
	
	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFC;

	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}

/**
 * @description: 失能HT04电机
 * @param {CAN_HandleTypeDef*} hcan
 * @param {uint16_t} id_range
 * @return {*}
 */
void Disable_HT04_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range)
{
	FDCAN_TxHeaderTypeDef tx_header;
	uint8_t		tx_data[8];
	// uint32_t	pTxMailbox;
	
	tx_header.Identifier = id_range;
	tx_header.IdType = FDCAN_STANDARD_ID;
	tx_header.TxFrameType = FDCAN_DATA_FRAME;
	tx_header.DataLength = 8;
	
	tx_data[0] = 0xFF;
	tx_data[1] = 0xFF;
	tx_data[2] = 0xFF;
	tx_data[3] = 0xFF;
	tx_data[4] = 0xFF;
	tx_data[5] = 0xFF;
	tx_data[6] = 0xFF;
	tx_data[7] = 0xFD;

	tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	tx_header.BitRateSwitch = FDCAN_BRS_ON;
	tx_header.FDFormat = FDCAN_FD_CAN;
	tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
	tx_header.MessageMarker = 0;
	
	HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, tx_data);
}
