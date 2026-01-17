#include "send_current_task.h"
#include "config.h"
#include "bsp_can.h"
#include "CAN_receive.h"
#include "cmsis_os.h"
#include "rc.h"
#include "chassis_task.h"
#include "mode_task.h"
#include "gimbal_task.h"
#include "chassis_power.h"
#include "shoot_task.h"
#include "trigger_task.h"
void current_task(void const * argument)
{
  /* USER CODE BEGIN current_task */
  vTaskDelay(30);
  /* Infinite loop */
  for(;;)
  {
    #ifdef GIMBAL_YAW_SENT
		yaw_ctrl_current();
#else
		Error_Yaw();
#endif
#ifdef GIMBAL_PITCH_SENT
		pitch_ctrl_current();
#else
		Error_Pitch();
#endif
		vTaskDelay(1);

#ifdef SHOOT_SEND
		shoot_ctrl_current();
#else
		Error_Shoot();
#endif
#ifdef RELAY
		Signal_relay();
#endif
#ifdef CAP
		SupPower_Mode_Change();
#endif
		vTaskDelay(1);

  }
  /* USER CODE END current_task */
}

/**
 * @brief 底盘电流发送
 * @note
 * @param
 */

void chassis_ctrl_current()
{
	//chassis_power_control_xj();

	if(rc_ctrl.rc.s_l == 2)
		set_motor_current(&hfdcan1,0x200,0,0,0,0); 	
	else
	 set_motor_current(&hfdcan1,0x200,CHASSIS.output[FL], CHASSIS.output[FR], CHASSIS.output[RL], CHASSIS.output[RR]); 		
}

/**
 * @brief 云台yaw电流发送
 * @note
 * @param
 */
void yaw_ctrl_current()
{
	if (mode.controls_state == RC_ctrl)
	{
		if(mode.gimbal_state != GIMBAL_IDLE)
		{
			if(damiao_yaw.ERR == 0)
				Enable_DM4310_motor(&hfdcan2, 0x05); 
			if(big_yaw.ERR==0)
				Enable_DM4310_motor(&hfdcan1, 0x02); 
		}
		else if (mode.gimbal_state == GIMBAL_IDLE)
		{
			if(damiao_yaw.ERR == 1)
				Disable_DM4310_motor(&hfdcan2, 0x05);
			if(big_yaw.ERR==1)
				Disable_DM4310_motor(&hfdcan1, 0x03);
		}
	}
	else //if (mode.controls_state == KEY_ctrl)
	{
		if(mode.gimbal_state != GIMBAL_IDLE)
		{
			if(damiao_yaw.ERR == 0)
				Enable_DM4310_motor(&hfdcan2, 0x05); 
			if(big_yaw.ERR==0)
				Enable_DM4310_motor(&hfdcan1, 0x02); 
		}
		else if (mode.gimbal_state == GIMBAL_IDLE)
		{
			if(damiao_yaw.ERR == 1)
				Disable_DM4310_motor(&hfdcan2, 0x05);
			if(big_yaw.ERR==1)
				Disable_DM4310_motor(&hfdcan1, 0x02);
		}
	}

	if (damiao_yaw.ERR == 1) 
		MIT_ctrl_motor(&hfdcan2, 0x05, 0, 0, 0, 0, GIMBAL.output_yaw); 
	else
		MIT_ctrl_motor(&hfdcan2, 0x05, 0, 0, 0, 0, 0);
	if (big_yaw.ERR == 1) 
		MIT_ctrl_motor(&hfdcan1, 0x02, 0, 0, 0, 0, GIMBAL.big_yaw_output); 
	else
		MIT_ctrl_motor(&hfdcan1, 0x02, 0, 0, 0, 0, 0);
}




/**
 * @brief yaw云台错误电流发送
 * @note
 * @param
 */
void Error_Yaw()
{
	MIT_ctrl_motor(&hfdcan2, 0x05, 0, 0, 0, 0, 0);
	MIT_ctrl_motor(&hfdcan1, 0x02, 0, 0, 0, 0, 0);
}

/**
 * @brief pitch云台正常电流发送
 * @note
 * @param
 */
void pitch_ctrl_current()
{
	if (mode.controls_state == RC_ctrl)
	{
		if(mode.gimbal_state != GIMBAL_IDLE)
		{
			if(damiao_pitch.ERR == 0)
				Enable_DM4310_motor(&hfdcan3, 0x04); 
			if(big_pitch.ERR==0)
				Enable_DM4310_motor(&hfdcan2, 0x03); 
		}
		else if (mode.gimbal_state == GIMBAL_IDLE)
		{
			if(damiao_pitch.ERR == 1)
				Disable_DM4310_motor(&hfdcan3, 0x04);
			if(big_pitch.ERR==1)
				Disable_DM4310_motor(&hfdcan2, 0x03);
		}		
	}
	else //if (mode.controls_state == KEY_ctrl)
	{
		if(mode.gimbal_state != GIMBAL_IDLE)
		{
			if(damiao_pitch.ERR == 0)
				Enable_DM4310_motor(&hfdcan3, 0x04); 
			if(big_pitch.ERR==0)
				Enable_DM4310_motor(&hfdcan2, 0x03); 
		}
		else if (mode.gimbal_state == GIMBAL_IDLE)
		{
			if(damiao_pitch.ERR == 1)
				Disable_DM4310_motor(&hfdcan3, 0x04);
			if(big_pitch.ERR==1)
				Disable_DM4310_motor(&hfdcan2, 0x03);
		}		
	}

	if (damiao_pitch.ERR == 1) 
		MIT_ctrl_motor(&hfdcan3, 0x04, 0, 0, 0, 0, GIMBAL.output_pitch); 
	else
		MIT_ctrl_motor(&hfdcan3, 0x04, 0, 0, 0, 0, 0);
	
	if (big_pitch.ERR == 1) 
		Pos_ctrl_motor(&hfdcan2, 0x03,GIMBAL.big_pitch_target,6);
	else
		Pos_ctrl_motor(&hfdcan2, 0x03,GIMBAL.big_pitch_target,0);
}

/**
 * @brief pitch云台错误电流发送
 * @note
 * @param
 */
void Error_Pitch()
{
	MIT_ctrl_motor(&hfdcan3, 0x04, 0, 0, 0, 0, 0);
	Pos_ctrl_motor(&hfdcan2, 0x03,GIMBAL.big_pitch_target,0);
}

/**
 * @brief 底盘错误电流发送
 * @note
 * @param
 */
void Error_Chassis()
{
	set_motor_current(&hfdcan1, 0x200, 0, 0, 0, 0);
}

/**
 * @brief 摩擦轮拨弹盘正常电流发送
 * @note
 * @param
 */
void shoot_ctrl_current()
{
	set_motor_current(&hfdcan2, 0x1ff, SHOOT.output[0], SHOOT.output[1],TRIGGER.output, 0);
}
/**
 * @brief 摩擦轮拨弹盘错误电流发送
 * @note
 * @param
 */
void Error_Shoot()
{
	set_motor_current(&hfdcan2, 0x1ff, 0, 0, 0, 0);
}

