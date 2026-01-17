#include "rc.h"
#include "bsp_rc.h"
#include "main.h"
#include "string.h"
#include "detect_task.h"

extern UART_HandleTypeDef huart5;
extern DMA_HandleTypeDef hdma_uart5_rx;


/**
  * @brief          remote control protocol resolution
  * @param[in]      sbus_buf: raw data point
  * @param[out]     rc_ctrl: remote control data struct point
  * @retval         none
  */
/**
  * @brief          遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指
  * @retval         none
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);

//遥控器控制变量
RC_ctrl_t rc_ctrl;

//接收原始数据，为18个字节，给了36个字节长度，防止DMA传输越界
uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];

/**
  * @brief          remote control init
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          遥控器初始化
  * @param[in]      none
  * @retval         none
  */int e=0;
void remote_control_init(void)
{e++;
    RC_init(&huart5, sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
}
/**
  * @brief          get remote control data point
  * @param[in]      none
  * @retval         remote control data point
  */
/**
  * @brief          获取遥控器数据指针
  * @param[in]      none
  * @retval         遥控器数据指针
  */
const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}



/**
  * @brief  USER USART5 Reception Event Callback.(SBUS remote_ctrl  遥控器)
  * @param  huart UART handle
  * @param  Size  Number of data available in application reception buffer (indicates a position in
  *               reception buffer until which, data are available)
  * @retval None
  */int jjj=0,ccc=0;
int length = 0;
 void USER_USART5_RxHandler(UART_HandleTypeDef *huart){

	 static uint16_t this_time_rx_len = 0;
	 
	 if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
   {
		  __HAL_UART_CLEAR_PEFLAG(huart);
		 
				/* Current memory buffer used is Memory 0 */
			if(((((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR) & DMA_SxCR_CT ) == RESET){
				ccc++;
							/* Disable DMA */
							//失效DMA
							__HAL_DMA_DISABLE(huart->hdmarx);
							
							/* Switch Memory 0 to Memory 1*/
							//设定缓冲区1
							((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR |= DMA_SxCR_CT;
				
							//get receive data length, length = set_data_length - remain_length
							//获取接收数据长度,长度 = 设定长度 - 剩余长度
							this_time_rx_len = SBUS_RX_BUF_NUM - (((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR);
							
							/* Reset the receive count */
							//重新设定数据长度  
							__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);
				
							/* Enable DMA */
							//使能DMA
							__HAL_DMA_ENABLE(huart->hdmarx);
				
				
				length = this_time_rx_len;

							/* Juge whether size is equal to the length of the received data */
							if(this_time_rx_len == RC_FRAME_LENGTH)
							{
							/* Memory 0 data update to remote_ctrl */

								
								//处理遥控器数据
										sbus_to_rc(sbus_rx_buf[0], &rc_ctrl);
										detect_hook(DBUS_TOE);
							}
							
					}
					/* Current memory buffer used is Memory 1 */
					else{jjj++;
							/* Current memory buffer used is Memory 1 */
								//disable DMA
								//失效DMA
							__HAL_DMA_DISABLE(huart->hdmarx);
						 
							/* Switch Memory 1 to Memory 0*/
							//设定缓冲区0
							((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->CR &= ~(DMA_SxCR_CT);
						 
							//get receive data length, length = set_data_length - remain_length
							//获取接收数据长度,长度 = 设定长度 - 剩余长度
							this_time_rx_len = SBUS_RX_BUF_NUM - (((DMA_Stream_TypeDef  *)huart->hdmarx->Instance)->NDTR);
						
							/* Reset the receive count */
							//重新设定数据长度
							__HAL_DMA_SET_COUNTER(huart->hdmarx,SBUS_RX_BUF_NUM);
						
							/* Enable DMA */
							//使能DMA
							__HAL_DMA_ENABLE(huart->hdmarx);

							if(this_time_rx_len == RC_FRAME_LENGTH)
							{
								/* Memory 1 to data update to remote_ctrl*/
								//处理遥控器数据
										sbus_to_rc(sbus_rx_buf[1], &rc_ctrl);
										detect_hook(DBUS_TOE);
							}
							
					}
		}
}

int hhh=0;
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl)
{hhh++;
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    rc_ctrl->rc.ch_r_h = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;//0
  rc_ctrl->rc.ch_r_s = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff;//1
  rc_ctrl->rc.ch_l_h = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff;//2
  rc_ctrl->rc.ch_l_s = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff;//3
  rc_ctrl->rc.s_r = ((sbus_buf[5] >> 4) & 0x0003);
  rc_ctrl->rc.s_l = ((sbus_buf[5] >> 4) & 0x000C) >> 2;
  rc_ctrl->rc.wheel = (sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07ff;

  rc_ctrl->mouse.vx = sbus_buf[6] | (sbus_buf[7] << 8);
  rc_ctrl->mouse.vy = sbus_buf[8] | (sbus_buf[9] << 8);
  rc_ctrl->mouse.vz = sbus_buf[10] | (sbus_buf[11] << 8);
  rc_ctrl->mouse.press_l = sbus_buf[12];
  rc_ctrl->mouse.press_r = sbus_buf[13];

  rc_ctrl->keyboard.v = sbus_buf[14] | (sbus_buf[15] << 8);
  rc_ctrl->keyboard.W = (sbus_buf[14] >> 0) & 0x01;
  rc_ctrl->keyboard.S = (sbus_buf[14] >> 1) & 0x01;
  rc_ctrl->keyboard.A = (sbus_buf[14] >> 2) & 0x01;
  rc_ctrl->keyboard.D = (sbus_buf[14] >> 3) & 0x01;
  rc_ctrl->keyboard.Shift = (sbus_buf[14] >> 4) & 0x01;
  rc_ctrl->keyboard.CTRL = (sbus_buf[14] >> 5) & 0x01;
  rc_ctrl->keyboard.Q = (sbus_buf[14] >> 6) & 0x01;
  rc_ctrl->keyboard.E = (sbus_buf[14] >> 7) & 0x01;

  rc_ctrl->keyboard.R = (sbus_buf[15] >> 0) & 0x01;
  rc_ctrl->keyboard.F = (sbus_buf[15] >> 1) & 0x01;
  rc_ctrl->keyboard.G = (sbus_buf[15] >> 2) & 0x01;
  rc_ctrl->keyboard.z = (sbus_buf[15] >> 3) & 0x01;
  rc_ctrl->keyboard.x = (sbus_buf[15] >> 4) & 0x01;
  rc_ctrl->keyboard.C = (sbus_buf[15] >> 5) & 0x01;
  rc_ctrl->keyboard.V = (sbus_buf[15] >> 6) & 0x01;
  rc_ctrl->keyboard.B = (sbus_buf[15] >> 7) & 0x01;

  rc_ctrl->rc.ch_r_h -= RC_CH_VALUE_OFFSET;
  rc_ctrl->rc.ch_r_s -= RC_CH_VALUE_OFFSET;
  rc_ctrl->rc.ch_l_h -= RC_CH_VALUE_OFFSET;
  rc_ctrl->rc.ch_l_s -= RC_CH_VALUE_OFFSET;
  rc_ctrl->rc.wheel -= RC_CH_VALUE_OFFSET;

  if ((rc_ctrl->keyboard.z == 1) && (rc_ctrl->keyboard.last_Z == 0))
    rc_ctrl->keyboard.flag_Z = !rc_ctrl->keyboard.flag_Z;
  rc_ctrl->keyboard.last_Z = rc_ctrl->keyboard.z;

  if ((rc_ctrl->keyboard.x == 1) && (rc_ctrl->keyboard.last_X == 0))
    rc_ctrl->keyboard.flag_X = !rc_ctrl->keyboard.flag_X;
  rc_ctrl->keyboard.last_X = rc_ctrl->keyboard.x;

  if ((rc_ctrl->keyboard.C == 1) && (rc_ctrl->keyboard.last_C == 0))
    rc_ctrl->keyboard.flag_C = !rc_ctrl->keyboard.flag_C;
  rc_ctrl->keyboard.last_C = rc_ctrl->keyboard.C;

  if ((rc_ctrl->keyboard.V == 1) && (rc_ctrl->keyboard.last_V == 0))
    rc_ctrl->keyboard.flag_V = !rc_ctrl->keyboard.flag_V;
  rc_ctrl->keyboard.last_V = rc_ctrl->keyboard.V;

  if ((rc_ctrl->keyboard.CTRL == 1) && (rc_ctrl->keyboard.last_Ctrl == 0))
    rc_ctrl->keyboard.flag_Ctrl = !rc_ctrl->keyboard.flag_Ctrl;
  rc_ctrl->keyboard.last_Ctrl = rc_ctrl->keyboard.CTRL;

  if ((rc_ctrl->keyboard.Q == 1) && (rc_ctrl->keyboard.last_Q == 0))
    rc_ctrl->keyboard.flag_Q = !rc_ctrl->keyboard.flag_Q;
  rc_ctrl->keyboard.last_Q = rc_ctrl->keyboard.Q;

  if ((rc_ctrl->keyboard.F == 1) && (rc_ctrl->keyboard.last_F == 0))
    rc_ctrl->keyboard.flag_F = !rc_ctrl->keyboard.flag_F;
  rc_ctrl->keyboard.last_F = rc_ctrl->keyboard.F;

  if ((rc_ctrl->keyboard.G == 1) && (rc_ctrl->keyboard.last_G == 0))
    rc_ctrl->keyboard.flag_G = !rc_ctrl->keyboard.flag_G;
  rc_ctrl->keyboard.last_G = rc_ctrl->keyboard.G;

  if ((rc_ctrl->keyboard.E == 1) && (rc_ctrl->keyboard.last_E == 0))
    rc_ctrl->keyboard.flag_E = !rc_ctrl->keyboard.flag_E;
  rc_ctrl->keyboard.last_E = rc_ctrl->keyboard.E;

  if ((rc_ctrl->keyboard.B == 1) && (rc_ctrl->keyboard.last_B == 0))
    rc_ctrl->keyboard.flag_B = !rc_ctrl->keyboard.flag_B;
  rc_ctrl->keyboard.last_B = rc_ctrl->keyboard.B;

  if ((rc_ctrl->keyboard.R == 1) && (rc_ctrl->keyboard.last_R == 0))
    rc_ctrl->keyboard.flag_R = !rc_ctrl->keyboard.flag_R;
  rc_ctrl->keyboard.last_R = rc_ctrl->keyboard.R;

  if ((rc_ctrl->mouse.press_r == 1) && (rc_ctrl->mouse.press_r_last == 0))
    rc_ctrl->mouse.press_r_flag = !rc_ctrl->mouse.press_r_flag;
  rc_ctrl->mouse.press_r_last = rc_ctrl->mouse.press_r;
	
	  WHEEL_STATE_Ctrl();//拨轮状态辨识
		KEY_STATE_Ctrl();//鼠标左键状态辨识
	  MCU_Reset();
}

/**
 * @brief 拨轮状态辨识
 * @param 
 */
int WHEEL_UP_TIME; 
int WHEEL_DOWN_TIME;
int WHEEL_LAST;
void WHEEL_STATE_Ctrl(void)
{
	
	if ( rc_ctrl.rc.wheel<-600 )
	{
		WHEEL_UP_TIME ++;
	}
	else if ( rc_ctrl.rc.wheel>600)
	{
		WHEEL_DOWN_TIME ++;

	}
if(rc_ctrl.rc.s_r==3||rc_ctrl.rc.s_r==1)
	{		
	//判断为非动作位
	if ( rc_ctrl.rc.wheel>=-600 && rc_ctrl.rc.wheel<=600 && WHEEL_LAST>=-600 && WHEEL_LAST<=600 )
	{
		rc_ctrl.rc.WHEEL_State = ZERO;
		WHEEL_DOWN_TIME = 0;
		WHEEL_UP_TIME = 0;
	}
	
	//UP--松开时进行判断SHORT or LONG
	
	if ( rc_ctrl.rc.wheel>=-600 && rc_ctrl.rc.wheel<=600 && WHEEL_LAST<-600 && WHEEL_UP_TIME<30 )
		rc_ctrl.rc.WHEEL_State = UP_SHORT;
	else if( rc_ctrl.rc.wheel<-600 && WHEEL_UP_TIME>=23 )
		rc_ctrl.rc.WHEEL_State = UP_LONG;
	
	//DOWN--松开时进行判断SHORT or LONG
	if ( rc_ctrl.rc.wheel>=-600 && rc_ctrl.rc.wheel<=600 && WHEEL_LAST>600 && WHEEL_DOWN_TIME<30 )
		rc_ctrl.rc.WHEEL_State = DOWN_SHORT;
	else if( rc_ctrl.rc.wheel>600 && WHEEL_DOWN_TIME>=30 )
		rc_ctrl.rc.WHEEL_State = DOWN_LONG;
	else if(rc_ctrl.rc.wheel>=-600 && rc_ctrl.rc.wheel<=600 && WHEEL_LAST>600 && WHEEL_DOWN_TIME>30)
		rc_ctrl.rc.WHEEL_State = STOP;
}
	
	
	WHEEL_LAST = rc_ctrl.rc.wheel;
}

/**
 * @brief 鼠标左键状态辨识
 * @param 
 */
int KEY_LEFT_TIME;
int KEY_LAST;
int KEY_RIGHT_TIME;
int KEY_LAST_R;
void KEY_STATE_Ctrl(void)
{
	
	
	if ( rc_ctrl.mouse.press_l == 1 )
	{
		KEY_LEFT_TIME ++;
	}
	else
	{
		KEY_LEFT_TIME = 0;
		rc_ctrl.mouse .KEY_L_State = NOP;
	}
	
	//松开时进行判断SHORT or LONG
	if ( rc_ctrl.mouse.press_l==1 && KEY_LEFT_TIME<30 )
		rc_ctrl.mouse .KEY_L_State  = PUSH_SHORT;
	else 
		if( rc_ctrl.mouse.press_l==1 && KEY_LEFT_TIME>=30 )
		rc_ctrl.mouse .KEY_L_State = PUSH_LONG;
	
	
	KEY_LAST = rc_ctrl.mouse.press_l;
	///////////////////////////////////////////////////////////////////上左下右
	if ( rc_ctrl.mouse.press_r == 1 )
	{
		KEY_RIGHT_TIME ++; 
	}
	else
	{
		KEY_RIGHT_TIME = 0;
		rc_ctrl.mouse .KEY_R_State = NOP;
	}
	
	//松开时进行判断SHORT or LONG
//	if ( rc_ctrl.mouse.press_r==1 && KEY_RIGHT_TIME<20 )
//		rc_ctrl.mouse .KEY_R_State  = PUSH_SHORT;
//	else 
	if( rc_ctrl.mouse.press_r==1 && KEY_RIGHT_TIME>=20 )
		rc_ctrl.mouse .KEY_R_State = PUSH_LONG;
	if(KEY_LAST_R == PUSH_LONG)
	{rc_ctrl.mouse .KEY_L_State = LONG_STOP;}
	
	KEY_LAST_R = rc_ctrl.mouse.press_r;
	
}


/**
 
 * @brief          MCU重新启动
 * @param[in]      
 * @retval  
 */ 
int MCU_count = 0;
void MCU_Reset(void)
{

	if(rc_ctrl.rc.wheel < -500)
	{
		MCU_count++;
	}
	else MCU_count = 0;
	
	if(MCU_count >250)
		HAL_NVIC_SystemReset();  //重启单片机
}
