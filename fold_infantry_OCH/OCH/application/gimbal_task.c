#include "gimbal_task.h"
#include "cmsis_os.h"
#include "mode_task.h"
#include "pid.h"
#include "config.h"
#include "rc.h"
#include "ins_task.h"
#include "lowpass.h"
#include "chassis_task.h"
#include "imu.h"
GIMBAL_t GIMBAL;
Modeling_Parameters_t Modeling_Parameters_yaw;


first_order_filter_type_t pitch_lowpass_key, yaw_lowpass_key;

//系统辨识
pid_type_def pid_yaw_angle_Recognition;
pid_type_def pid_yaw_speed_Recognition;
pid_type_def pid_pitch_angle_Recognition;
pid_type_def pid_pitch_speed_Recognition;

// 无视觉
pid_type_def pid_yaw_angle;
pid_type_def pid_yaw_speed;
pid_type_def pid_pitch_angle;
pid_type_def pid_pitch_speed;
pid_type_def pid_big_yaw_angle;
pid_type_def pid_big_yaw_speed;
//小yaw电机编码器值pid
pid_type_def pid_yaw_angle_pos;
pid_type_def pid_yaw_speed_pos;
// 折叠
pid_type_def pid_yaw_angle_fold;
pid_type_def pid_yaw_speed_fold;
pid_type_def pid_pitch_angle_fold;
pid_type_def pid_pitch_speed_fold;
pid_type_def pid_big_yaw_angle_fold;
pid_type_def pid_big_yaw_speed_fold;

// 自瞄装甲板
pid_type_def pid_yaw_vision_armor_angle;
pid_type_def pid_yaw_vision_armor_speed;
pid_type_def pid_pitch_vision_armor_angle;
pid_type_def pid_pitch_vision_armor_speed;
pid_type_def pid_big_yaw_vision_armor_angle;
pid_type_def pid_big_yaw_vision_armor_speed;

// 打符
pid_type_def pid_yaw_vision_buff_angle;
pid_type_def pid_yaw_vision_buff_speed;
pid_type_def pid_pitch_vision_buff_angle;
pid_type_def pid_pitch_vision_buff_speed;
pid_type_def pid_big_yaw_vision_buff_angle;
pid_type_def pid_big_yaw_vision_buff_speed;

float low_pass_yaw_key_num[1] = {LowPass_YAW_KEY_NUM};
float low_pass_pitch_key_num[1] = {LowPass_PITCH_KEY_NUM};

void gimbal_task(void const * argument)
{
  /* USER CODE BEGIN gimbal_task */
  gimbal_init();
  vTaskDelay(10);
  /* Infinite loop */
  for(;;)
  {
	switch (mode.controls_state)
	{
	case RC_ctrl:
		gimbal_mode_rc_ctrl();
		break;
	case KEY_ctrl:
	gimbal_mode_key_ctrl();
		break;
	default:
		break;
	}
	fold_state_judge();
	gimbal_pid_calc();
	GIMBAL.last_mode =mode.gimbal_state;
    vTaskDelay(1);
  }
  /* USER CODE END gimbal_task */
}

void gimbal_init()
{
    	//系统辨识参数
	Modeling_Parameters_yaw.Inertia=0.0f;
	Modeling_Parameters_yaw.Viscosity_coefficient=0.0f;
	Modeling_Parameters_yaw.Gravity=0;
	Modeling_Parameters_yaw.F_Coulomb=0.0f;
	
	mode.gimbal_state=GIMBAL_IDLE;
	GIMBAL.PT_flag = 0;
	GIMBAL.last_mode =GIMBAL_IDLE;
	GIMBAL.IF_DT_OVER=1;
	GIMBAL.IF_FOLD_OVER=1;
	GIMBAL.u_turn_cnt[0]=GIMBAL.u_turn_cnt[1]=GIMBAL.u_turn_cnt[2]=GIMBAL.u_turn_cnt[3]=0;

	// GIMBAL.fold_yaw_pos = record_small_yaw_pos();
	// GIMBAL.fold_big_pitch_pos = record_big_pitch_pos();
	first_order_filter_init(&yaw_lowpass_key, LowPass_YAW_KEY_TIME, low_pass_yaw_key_num);
	first_order_filter_init(&pitch_lowpass_key, LowPass_PITCH_KEY_TIME, low_pass_pitch_key_num);

  	//系统辨识
	PID_init(&pid_yaw_angle_Recognition, PID_YAW_ANGLE_RECO_MODE, PID_YAW_ANGLE_RECO_KP, PID_YAW_ANGLE_RECO_KI, PID_YAW_ANGLE_RECO_KD, PID_YAW_ANGLE_RECO_IMAX_OUT, PID_YAW_ANGLE_RECO_MAX_OUT);
	PID_init(&pid_yaw_speed_Recognition, PID_YAW_SPEED_RECO_MODE, PID_YAW_SPEED_RECO_KP, PID_YAW_SPEED_RECO_KI, PID_YAW_SPEED_RECO_KD, PID_YAW_SPEED_RECO_IMAX_OUT, PID_YAW_SPEED_RECO_MAX_OUT);
	PID_init(&pid_pitch_angle_Recognition, PID_PITCH_ANGLE_RECO_MODE, PID_PITCH_ANGLE_RECO_KP, PID_PITCH_ANGLE_RECO_KI, PID_PITCH_ANGLE_RECO_KD, PID_PITCH_ANGLE_RECO_IMAX_OUT, PID_PITCH_ANGLE_RECO_MAX_OUT);
	PID_init(&pid_pitch_speed_Recognition, PID_PITCH_SPEED_RECO_MODE, PID_PITCH_SPEED_RECO_KP, PID_PITCH_SPEED_RECO_KI, PID_PITCH_SPEED_RECO_KD, PID_PITCH_SPEED_RECO_IMAX_OUT, PID_PITCH_SPEED_RECO_MAX_OUT);

	// 无视觉(正常模式)
	PID_init(&pid_yaw_angle, PID_YAW_ANGLE_MODE, PID_YAW_ANGLE_KP, PID_YAW_ANGLE_KI, PID_YAW_ANGLE_KD, PID_YAW_ANGLE_IMAX_OUT, PID_YAW_ANGLE_MAX_OUT);
	PID_init(&pid_yaw_speed, PID_YAW_SPEED_MODE, PID_YAW_SPEED_KP, PID_YAW_SPEED_KI, PID_YAW_SPEED_KD, PID_YAW_SPEED_IMAX_OUT, PID_YAW_SPEED_MAX_OUT);
	PID_init(&pid_pitch_angle, PID_PITCH_ANGLE_MODE, PID_PITCH_ANGLE_KP, PID_PITCH_ANGLE_KI, PID_PITCH_ANGLE_KD, PID_PITCH_ANGLE_IMAX_OUT, PID_PITCH_ANGLE_MAX_OUT);
	PID_init(&pid_pitch_speed, PID_PITCH_SPEED_MODE, PID_PITCH_SPEED_KP, PID_PITCH_SPEED_KI, PID_PITCH_SPEED_KD, PID_PITCH_SPEED_IMAX_OUT, PID_PITCH_SPEED_MAX_OUT);
	PID_init(&pid_big_yaw_angle,PID_BIG_YAW_ANGLE_MODE,PID_BIG_YAW_ANGLE_KP,PID_BIG_YAW_ANGLE_KI,PID_BIG_YAW_ANGLE_KD,PID_BIG_YAW_ANGLE_IMAX_OUT,PID_BIG_YAW_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_speed,PID_BIG_YAW_SPEED_MODE,PID_BIG_YAW_SPEED_KP,PID_BIG_YAW_SPEED_KI,PID_BIG_YAW_SPEED_KD,PID_BIG_YAW_SPEED_IMAX_OUT,PID_BIG_YAW_SPEED_MAX_OUT);
	PID_init(&pid_yaw_angle_pos, PID_MOTOR_ANGLE_MODE, PID_MOTOR_ANGLE_KP, PID_MOTOR_ANGLE_KI, PID_MOTOR_ANGLE_KD, PID_MOTOR_ANGLE_IOUT_MAX, PID_MOTOR_ANGLE_OUT_MAX);
	PID_init(&pid_yaw_speed_pos, PID_MOTOR_SPEED_MODE, PID_MOTOR_SPEED_KP, PID_MOTOR_SPEED_KI, PID_MOTOR_SPEED_KD, PID_MOTOR_SPEED_IOUT_MAX, PID_MOTOR_SPEED_OUT_MAX);
	//折叠模式
	PID_init(&pid_yaw_angle, PID_YAW_FOLD_ANGLE_MODE, PID_YAW_FOLD_ANGLE_KP, PID_YAW_FOLD_ANGLE_KI, PID_YAW_FOLD_ANGLE_KD, PID_YAW_FOLD_ANGLE_IMAX_OUT, PID_YAW_FOLD_ANGLE_MAX_OUT);
	PID_init(&pid_yaw_speed, PID_YAW_FOLD_SPEED_MODE, PID_YAW_FOLD_SPEED_KP, PID_YAW_FOLD_SPEED_KI, PID_YAW_FOLD_SPEED_KD, PID_YAW_FOLD_SPEED_IMAX_OUT, PID_YAW_FOLD_SPEED_MAX_OUT);
	PID_init(&pid_pitch_angle, PID_PITCH_FOLD_ANGLE_MODE, PID_PITCH_FOLD_ANGLE_KP, PID_PITCH_FOLD_ANGLE_KI, PID_PITCH_FOLD_ANGLE_KD, PID_PITCH_FOLD_ANGLE_IMAX_OUT, PID_PITCH_FOLD_ANGLE_MAX_OUT);
	PID_init(&pid_pitch_speed, PID_PITCH_FOLD_SPEED_MODE, PID_PITCH_FOLD_SPEED_KP, PID_PITCH_FOLD_SPEED_KI, PID_PITCH_FOLD_SPEED_KD, PID_PITCH_FOLD_SPEED_IMAX_OUT, PID_PITCH_FOLD_SPEED_MAX_OUT);
	PID_init(&pid_big_yaw_angle_fold,PID_BIG_YAW_FOLD_ANGLE_MODE,PID_BIG_YAW_FOLD_ANGLE_KP,PID_BIG_YAW_FOLD_ANGLE_KI,PID_BIG_YAW_FOLD_ANGLE_KD,PID_BIG_YAW_FOLD_ANGLE_IMAX_OUT,PID_BIG_YAW_FOLD_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_speed_fold,PID_BIG_YAW_FOLD_SPEED_MODE,PID_BIG_YAW_FOLD_SPEED_KP,PID_BIG_YAW_FOLD_SPEED_KI,PID_BIG_YAW_FOLD_SPEED_KD,PID_BIG_YAW_FOLD_SPEED_IMAX_OUT,PID_BIG_YAW_FOLD_SPEED_MAX_OUT);
	// 装甲板
	PID_init(&pid_yaw_vision_armor_angle, PID_YAW_VISION_ARMOR_ANGLE_MODE, PID_YAW_VISION_ARMOR_ANGLE_KP, PID_YAW_VISION_ARMOR_ANGLE_KI, PID_YAW_VISION_ARMOR_ANGLE_KD, PID_YAW_VISION_ARMOR_ANGLE_IMAX_OUT, PID_YAW_VISION_ARMOR_ANGLE_MAX_OUT);
	PID_init(&pid_yaw_vision_armor_speed, PID_YAW_VISION_ARMOR_SPEED_MODE, PID_YAW_VISION_ARMOR_SPEED_KP, PID_YAW_VISION_ARMOR_SPEED_KI, PID_YAW_VISION_ARMOR_SPEED_KD, PID_YAW_VISION_ARMOR_SPEED_IMAX_OUT, PID_YAW_VISION_ARMOR_SPEED_MAX_OUT);
	PID_init(&pid_pitch_vision_armor_angle, PID_PITCH_VISION_ARMOR_ANGLE_MODE, PID_PITCH_VISION_ARMOR_ANGLE_KP, PID_PITCH_VISION_ARMOR_ANGLE_KI, PID_PITCH_VISION_ARMOR_ANGLE_KD, PID_PITCH_VISION_ARMOR_ANGLE_IMAX_OUT, PID_PITCH_VISION_ARMOR_ANGLE_MAX_OUT);
	PID_init(&pid_pitch_vision_armor_speed, PID_PITCH_VISION_ARMOR_SPEED_MODE, PID_PITCH_VISION_ARMOR_SPEED_KP, PID_PITCH_VISION_ARMOR_SPEED_KI, PID_PITCH_VISION_ARMOR_SPEED_KD, PID_PITCH_VISION_ARMOR_SPEED_IMAX_OUT, PID_PITCH_VISION_ARMOR_SPEED_MAX_OUT);
	PID_init(&pid_big_yaw_vision_armor_angle, PID_BIG_YAW_VISION_ARMOR_ANGLE_MODE, PID_BIG_YAW_VISION_ARMOR_ANGLE_KP, PID_BIG_YAW_VISION_ARMOR_ANGLE_KI, PID_BIG_YAW_VISION_ARMOR_ANGLE_KD, PID_BIG_YAW_VISION_ARMOR_ANGLE_IMAX_OUT, PID_BIG_YAW_VISION_ARMOR_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_vision_armor_speed, PID_BIG_YAW_VISION_ARMOR_SPEED_MODE, PID_BIG_YAW_VISION_ARMOR_SPEED_KP, PID_BIG_YAW_VISION_ARMOR_SPEED_KI, PID_BIG_YAW_VISION_ARMOR_SPEED_KD, PID_BIG_YAW_VISION_ARMOR_SPEED_IMAX_OUT, PID_BIG_YAW_VISION_ARMOR_SPEED_MAX_OUT);
	// buff
	PID_init(&pid_yaw_vision_buff_angle, PID_YAW_VISION_BUFF_ANGLE_MODE, PID_YAW_VISION_BUFF_ANGLE_KP, PID_YAW_VISION_BUFF_ANGLE_KI, PID_YAW_VISION_BUFF_ANGLE_KD, PID_YAW_VISION_BUFF_ANGLE_IMAX_OUT, PID_YAW_VISION_BUFF_ANGLE_MAX_OUT);
	PID_init(&pid_yaw_vision_buff_speed, PID_YAW_VISION_BUFF_SPEED_MODE, PID_YAW_VISION_BUFF_SPEED_KP, PID_YAW_VISION_BUFF_SPEED_KI, PID_YAW_VISION_BUFF_SPEED_KD, PID_YAW_VISION_BUFF_SPEED_IMAX_OUT, PID_YAW_VISION_BUFF_SPEED_MAX_OUT);
	PID_init(&pid_pitch_vision_buff_angle, PID_PITCH_VISION_BUFF_ANGLE_MODE, PID_PITCH_VISION_BUFF_ANGLE_KP, PID_PITCH_VISION_BUFF_ANGLE_KI, PID_PITCH_VISION_BUFF_ANGLE_KD, PID_PITCH_VISION_BUFF_ANGLE_IMAX_OUT, PID_PITCH_VISION_BUFF_ANGLE_MAX_OUT);
	PID_init(&pid_pitch_vision_buff_speed, PID_PITCH_VISION_BUFF_SPEED_MODE, PID_PITCH_VISION_BUFF_SPEED_KP, PID_PITCH_VISION_BUFF_SPEED_KI, PID_PITCH_VISION_BUFF_SPEED_KD, PID_PITCH_VISION_BUFF_SPEED_IMAX_OUT, PID_PITCH_VISION_BUFF_SPEED_MAX_OUT);
	PID_init(&pid_big_yaw_vision_buff_angle,PID_BIG_YAW_VISION_BUFF_ANGLE_MODE,PID_BIG_YAW_VISION_BUFF_ANGLE_KP,PID_BIG_YAW_VISION_BUFF_ANGLE_KI,PID_BIG_YAW_VISION_BUFF_ANGLE_KD,PID_BIG_YAW_VISION_BUFF_ANGLE_IMAX_OUT,PID_BIG_YAW_VISION_BUFF_ANGLE_MAX_OUT);
	PID_init(&pid_big_yaw_vision_buff_speed,PID_BIG_YAW_VISION_BUFF_SPEED_MODE,PID_BIG_YAW_VISION_BUFF_SPEED_KP,PID_BIG_YAW_VISION_BUFF_SPEED_KI,PID_BIG_YAW_VISION_BUFF_SPEED_KD,PID_BIG_YAW_VISION_BUFF_SPEED_IMAX_OUT,PID_BIG_YAW_VISION_BUFF_SPEED_MAX_OUT);
}

/**
 * @brief 云台pid计算
 * @note
 * @param
 */
void gimbal_pid_calc()
{
	switch(mode.gimbal_state)
	{
		case GIMBAL_NORMAL:
		if(mode.controls_state==RC_ctrl)
		{
			PID_calc(&pid_pitch_angle, imu.pitch, GIMBAL.pitch_target);
			GIMBAL.output_pitch = PID_calc(&pid_pitch_speed, imu.gyro[1], pid_pitch_angle.out); 
			PID_calc(&pid_big_yaw_angle_fold, INS.Yaw,GIMBAL.big_yaw_target);
			GIMBAL.big_yaw_output=PID_calc(&pid_big_yaw_speed_fold,INS.Gyro[2],pid_big_yaw_angle_fold.out);

			if(GIMBAL.IF_DT_OVER==1)
			{
				PID_calc(&pid_yaw_angle, imu.yaw, GIMBAL.yaw_target);
				GIMBAL.output_yaw = PID_calc(&pid_yaw_speed, imu.gyro[2], pid_yaw_angle.out); 
			}
			else
			{
				PID_calc(&pid_yaw_angle_pos, damiao_yaw.POS, GIMBAL.yaw_target);
				GIMBAL.output_yaw = PID_calc(&pid_yaw_speed_pos, damiao_yaw.VEL, pid_yaw_angle_pos.out); 
			}
		}
		else//KEY_ctrl
		{
			PID_calc(&pid_pitch_angle, imu.pitch, GIMBAL.lowpass_pitch_target);
			GIMBAL.output_pitch = PID_calc(&pid_pitch_speed, imu.gyro[1], pid_pitch_angle.out);
			PID_calc(&pid_big_yaw_angle_fold, INS.Yaw,GIMBAL.big_yaw_target);
			GIMBAL.big_yaw_output=PID_calc(&pid_big_yaw_speed_fold,INS.Gyro[2],pid_big_yaw_angle_fold.out);
			if (GIMBAL.IF_DT_OVER == 1)
			{
				PID_calc(&pid_yaw_angle, imu.yaw, GIMBAL.lowpass_yaw_target);
				GIMBAL.output_yaw = PID_calc(&pid_yaw_speed, imu.gyro[2], pid_yaw_angle.out); 
			}
			else
			{
				PID_calc(&pid_yaw_angle_pos, damiao_yaw.POS, GIMBAL.yaw_target);
				GIMBAL.output_yaw = PID_calc(&pid_yaw_speed_pos, damiao_yaw.VEL, pid_yaw_angle_pos.out); 
			}
		}
		break;
		case GIMBAL_FOLD:
			PID_calc(&pid_pitch_angle_fold, imu.pitch, GIMBAL.pitch_target);
			GIMBAL.output_pitch = PID_calc(&pid_pitch_speed_fold, imu.gyro[1], pid_pitch_angle_fold.out); 
			PID_calc(&pid_big_yaw_angle_fold, INS.Yaw,GIMBAL.big_yaw_target);
			GIMBAL.big_yaw_output=PID_calc(&pid_big_yaw_speed_fold,INS.Gyro[2],pid_big_yaw_angle_fold.out);
			
			if(GIMBAL.IF_DT_OVER==1)
			{
				PID_calc(&pid_yaw_angle_fold, imu.yaw, GIMBAL.yaw_target);
				GIMBAL.output_yaw = PID_calc(&pid_yaw_speed_fold, imu.gyro[2], pid_yaw_angle_fold.out); 
			}
			else
			{
				PID_calc(&pid_yaw_angle_pos, damiao_yaw.POS, GIMBAL.yaw_target);
				GIMBAL.output_yaw = PID_calc(&pid_yaw_speed_pos, damiao_yaw.VEL, pid_yaw_angle_pos.out); 
			}
		break;
		case GIMBAL_VISION:
			// pitch
			PID_calc(&pid_pitch_vision_armor_angle, imu.pitch, GIMBAL.pitch_target);
			GIMBAL.output_pitch = PID_calc(&pid_pitch_vision_armor_speed, imu.gyro[1], pid_pitch_vision_armor_angle.out);
			// small yaw
			PID_calc(&pid_yaw_vision_armor_angle, imu.yaw, GIMBAL.yaw_target);
			GIMBAL.output_yaw = PID_calc(&pid_yaw_vision_armor_speed, imu.gyro[2], pid_yaw_vision_armor_angle.out);
			// big yaw
			PID_calc(&pid_big_yaw_vision_armor_angle, INS.Yaw, GIMBAL.big_yaw_target);
			GIMBAL.big_yaw_output = PID_calc(&pid_big_yaw_vision_armor_speed, INS.Gyro[2], pid_big_yaw_vision_armor_angle.out);
		break;
		case GIMBAL_IDLE:
			GIMBAL.output_yaw=0;
			GIMBAL.output_pitch=0;
			GIMBAL.big_yaw_output=0;
		break;
		default:

		break;
	}


}

/**********************************遥控器控制云台***********************************/
/**
 * @brief gimbal_mode_rc_ctrl
 * @note
 * @param
 */
void gimbal_mode_rc_ctrl()
{
	switch (mode.gimbal_state)
	{
	case GIMBAL_IDLE:
		gimbal_mode_rc_idle();
		break;
	case GIMBAL_NORMAL:
		gimbal_mode_rc_normal();
		break;
	case GIMBAL_VISION:
		gimbal_mode_rc_vision();
		break;
	case GIMBAL_FOLD:
		gimbal_mode_rc_fold();
		break;
	default:
		gimbal_mode_rc_idle();
		break;
	}
}

void gimbal_mode_rc_idle()
{
	GIMBAL.yaw_target = imu.yaw;
	GIMBAL.pitch_target = imu.pitch;
	GIMBAL.big_yaw_target = INS.Yaw;
	GIMBAL.big_pitch_target = NORMAL_BIG_PITCH_ANGLE;
	GIMBAL.pitch_target = pitch_protect(GIMBAL.pitch_target);
	GIMBAL.yaw_target=zero_180(GIMBAL.yaw_target);
}

void gimbal_mode_rc_normal()
{
	GIMBAL.yaw_target -= rc_ctrl.rc.ch_l_h * SENSITIVITY_YAW_RC;
	GIMBAL.big_pitch_target=NORMAL_BIG_PITCH_ANGLE;//固定角度
	//大yaw控制逻辑
	GIMBAL.big_yaw_diff_angle=zero_180(imu.yaw-INS.Yaw);
	GIMBAL.big_to_small_yaw_minus=zero_180(GIMBAL.big_yaw_target-GIMBAL.big_yaw_diff_angle);
	GIMBAL.ratio_yaw = -(GIMBAL.big_to_small_yaw_minus)/50.0f;
	GIMBAL.big_yaw_target+=GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.1f;
	
	if (GIMBAL.PT_flag == 0)
		GIMBAL.pitch_target -= rc_ctrl.rc.ch_l_s * SENSITIVITY_PITCH_RC;
 	else
	{
		if (fabs(GIMBAL.pitch_target - imu.pitch) < 2.0f && fabs(-imu.pitch) > 8)
		{
			if (imu.pitch < -5.0f)
			{
				GIMBAL.pitch_target = imu.pitch + 3.0f;
			}
			else if (imu.pitch > 5.0f)
			{
				GIMBAL.pitch_target = imu.pitch - 3.0f;
			}			
		}
		else if (fabs(-imu.pitch) <= 8)
		{
			GIMBAL.pitch_target = 0.0f;
			GIMBAL.PT_flag = 0;
		}
	}
 	
	

	GIMBAL.yaw_target=zero_180(GIMBAL.yaw_target);
    GIMBAL.pitch_target = pitch_protect(GIMBAL.pitch_target);
	turn_round();
	
}

void gimbal_mode_rc_vision()
{
	if (GIMBAL.found_flag) 
	{
		if (mode.vision_switch_state == VISION_ARMOR)
		{
			GIMBAL.yaw_target = GIMBAL.yaw_vision_target;
			GIMBAL.pitch_target = GIMBAL.pitch_vision_target;
			
		}
		else if(mode.vision_switch_state==VISION_SMALL_BUFF||mode.vision_switch_state==VISION_BIG_BUFF)
		{
			GIMBAL.yaw_target=GIMBAL.yaw_vision_target;
			GIMBAL.pitch_target=GIMBAL.pitch_vision_target;
		}
	}
	else
	{
		GIMBAL.yaw_target -= rc_ctrl.rc.ch_l_h * SENSITIVITY_YAW_RC;
		GIMBAL.pitch_target -= rc_ctrl.rc.ch_l_s * SENSITIVITY_PITCH_RC;
	}
	//大yaw控制逻辑
	GIMBAL.big_yaw_diff_angle=zero_180(imu.yaw-INS.Yaw);
	GIMBAL.big_to_small_yaw_minus=zero_180(GIMBAL.big_yaw_target-GIMBAL.big_yaw_diff_angle);
	GIMBAL.ratio_yaw = -(GIMBAL.big_to_small_yaw_minus)/50.0f;
	GIMBAL.big_yaw_target+=GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.1f;

	GIMBAL.yaw_target=zero_180(GIMBAL.yaw_target);
    GIMBAL.pitch_target = pitch_protect(GIMBAL.pitch_target);
}

void gimbal_mode_rc_fold()
{
	GIMBAL.yaw_target=FOLD_SMALL_YAW_ANGLE;
	GIMBAL.big_yaw_target-= rc_ctrl.mouse.vx * SENSITIVITY_YAW_MOUSE;
	GIMBAL.pitch_target=0;
	GIMBAL.big_pitch_target=FOLD_BIG_PITCH_ANGLE;

	
}

/**********************************键鼠控制云台***********************************/
/**
 * @brief gimbal_mode_key_ctrl
 * @note
 * @param
 */
void gimbal_mode_key_ctrl()
{
	switch (mode.gimbal_state)
	{
	case GIMBAL_IDLE:
		gimbal_mode_key_idle();
		break;
	case GIMBAL_NORMAL:
		gimbal_mode_key_normal();
		break;
	case GIMBAL_VISION:
		gimbal_mode_key_vision();
		break;
		case GIMBAL_FOLD:
		gimbal_mode_key_fold();
		break;
	default:
		gimbal_mode_key_idle();
		break;
	}
}

void gimbal_mode_key_idle()
{
	GIMBAL.yaw_target = imu.yaw;
	GIMBAL.big_yaw_target = INS.Yaw;
	GIMBAL.pitch_target = imu.pitch;
	GIMBAL.big_pitch_target=NORMAL_BIG_PITCH_ANGLE;
	GIMBAL.yaw_target = zero_180(GIMBAL.yaw_target);
	GIMBAL.pitch_target = pitch_protect(GIMBAL.pitch_target);
}

void gimbal_mode_key_normal()
{
	GIMBAL.yaw_target -= rc_ctrl.mouse.vx * SENSITIVITY_YAW_MOUSE;
	GIMBAL.lowpass_yaw_target = first_order_filter_cali(&yaw_lowpass_key, GIMBAL.yaw_target);

	GIMBAL.big_pitch_target=NORMAL_BIG_PITCH_ANGLE;//固定角度
	GIMBAL.big_yaw_diff_angle=zero_180(imu.yaw-INS.Yaw);
	GIMBAL.big_to_small_yaw_minus=zero_180(GIMBAL.big_yaw_target-GIMBAL.big_yaw_diff_angle);
	GIMBAL.ratio_yaw = -(GIMBAL.big_to_small_yaw_minus)/50.0f;
	GIMBAL.big_yaw_target+=GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*GIMBAL.ratio_yaw*0.1f;
	
	if (GIMBAL.PT_flag == 0)
	{
		GIMBAL.pitch_target -= rc_ctrl.mouse.vy * SENSITIVITY_PITCH_MOUSE;
	}
	else
	{
		if (fabs(GIMBAL.pitch_target - imu.pitch) < 2.0f && fabs(-imu.pitch) > 8)
		{
			if (imu.pitch < -5.0f)
			{
				GIMBAL.pitch_target = imu.pitch + 3.0f;
			}
			else if (imu.pitch > 5.0f)
			{
				GIMBAL.pitch_target = imu.pitch - 3.0f;
			}
		}
		else if (fabs(-imu.pitch) <= 8)
		{
			GIMBAL.pitch_target = 0.0f;
			GIMBAL.PT_flag = 0;
		}
	}

	

	GIMBAL.lowpass_pitch_target = first_order_filter_cali(&pitch_lowpass_key, GIMBAL.pitch_target);
	GIMBAL.pitch_target = pitch_protect(GIMBAL.pitch_target);
	GIMBAL.yaw_target=zero_180(GIMBAL.yaw_target);
	turn_round();
	

}

void gimbal_mode_key_vision()
{
	if (GIMBAL.found_flag) 
	{
		if (mode.vision_switch_state == VISION_ARMOR)
		{
			GIMBAL.yaw_target = GIMBAL.yaw_vision_target;
			GIMBAL.pitch_target = GIMBAL.pitch_vision_target;

		}
		else if(mode.vision_switch_state==VISION_SMALL_BUFF||mode.vision_switch_state==VISION_BIG_BUFF)
		{
			GIMBAL.yaw_target=GIMBAL.yaw_vision_target;
			GIMBAL.pitch_target=GIMBAL.pitch_vision_target;
		}
	}
	else
	{
		GIMBAL.yaw_target -= rc_ctrl.mouse.vx * SENSITIVITY_YAW_MOUSE;
		GIMBAL.pitch_target -= rc_ctrl.mouse.vy * SENSITIVITY_PITCH_MOUSE;
	}

}

void gimbal_mode_key_fold()
{
	GIMBAL.yaw_target=FOLD_SMALL_YAW_ANGLE;
	GIMBAL.big_yaw_target-= rc_ctrl.mouse.vx * SENSITIVITY_YAW_MOUSE;
	GIMBAL.pitch_target=0;
	GIMBAL.big_pitch_target=GIMBAL.fold_big_pitch_pos;
	
}

/*********************************其他功能*****************************************/
/**
 * @brief pitch限位
 * @note
 * @param
 */
float pitch_protect(float data)
{
	// pitch
	if (data > 17.0f)
		data = 17.0f;
	else if (data < -31.0f)
		data = -31.0f;
	return data;
}

//  // 掉头完成判断
// void gimbal_task_key_dt_judge(void)
// {
// 	if (GIMBAL.IF_DT_OVER == 0)
// 	{
// 		GIMBAL.IF_DT = 0;
// 		if (fabs(GIMBAL.yaw_target - imu.yaw) <= 5)
// 		{
// 			GIMBAL.IF_DT_OVER = 1;			
// 		}
// 		else if (fabs(GIMBAL.yaw_target - imu.yaw) > 5)
// 		{
// 			GIMBAL.IF_DT_OVER = 0;
// 			mode.chassis_state=CHASSIS_IDLE;
// 		}
// 	}
	
// }

// /**
//  * @brief 掉头
//  * @note
//  * @param
//  */
// void gimbal_u_turn()
// {

// 	if (mode.gimbal_state == GIMBAL_NORMAL)
// 	{
// 		if (GIMBAL.IF_DT == 1 && GIMBAL.IF_DT_OVER == 0) // 云台掉头
// 		{
// 			GIMBAL.yaw_target = imu.yaw + 180;
// 			CHASSIS.front_set_num ^= 1;
// 			mode.chassis_state=CHASSIS_IDLE;
			
// 		}
// 	}

// 	gimbal_task_key_dt_judge(); // 云台掉头完成判断
// }
void turn_round_over()
{
	if(GIMBAL.IF_DT_OVER == 0)
	{
		GIMBAL.IF_DT = 0;
		mode.chassis_state=CHASSIS_IDLE;
		if (fabs(GIMBAL.big_yaw_target - INS.Yaw) <= 5)
		{
			GIMBAL.IF_DT_OVER = 1;
			GIMBAL.yaw_target=imu.yaw;			
		}
		else if (fabs(GIMBAL.big_yaw_target - INS.Yaw) > 5)
		{
			GIMBAL.IF_DT_OVER = 0;
			mode.chassis_state=CHASSIS_IDLE;
		}
		
	}
				
}
void turn_round()
{
	if(GIMBAL.IF_DT==1&&GIMBAL.IF_DT_OVER==0)//触发掉头
	{
		GIMBAL.big_yaw_target+=180.0f;
		CHASSIS.front_set_num ^= 1;
		mode.chassis_state=CHASSIS_IDLE;
		GIMBAL.fold_yaw_pos=record_small_yaw_pos();
	}
	if(mode.gimbal_state==GIMBAL_NORMAL&&mode.gimbal_state==GIMBAL_FOLD)
	{
		GIMBAL.yaw_target=GIMBAL.fold_yaw_pos;		
	}

	turn_round_over();
}
 
// void u_turn_over()
// {	
// 	if(GIMBAL.IF_DT_OVER == 0)
// 	{
// 		GIMBAL.IF_DT = 0;
// 		mode.chassis_state=CHASSIS_IDLE;
// 		if(mode.gimbal_state==GIMBAL_NORMAL)
// 		{
// 			if(fabs(imu.yaw-INS.Yaw)<5.0f&&GIMBAL.u_turn_cnt[GIMBAL.u_turn_index]==1&&mode.gimbal_state==GIMBAL_NORMAL&&GIMBAL.u_turn_index<3)
// 			{//开始下一次掉头条件:1.索引值<3 2.分次掉头计数值为1 3.前一次大小yaw角度差小于5°
// 			//开始进行一次掉头：1.目标角+=45° 2.前一次掉头标志位清零 3.索引值递增
// 				GIMBAL.yaw_target+=45.0f;
// 				GIMBAL.u_turn_cnt[GIMBAL.u_turn_index]=0;
// 				GIMBAL.u_turn_index++;
// 			}
// 			//判断完整掉头完成 1.索引值=3 2.第四次掉头完成 3.大小yaw角度差小于5°	
// 			if (GIMBAL.u_turn_index==3&&GIMBAL.u_turn_cnt[GIMBAL.u_turn_index]==0&&fabs(imu.yaw-INS.Yaw)<5.0f)
// 			{
// 				GIMBAL.IF_DT_OVER = 1;
// 			}
// 		}
// 		else if(mode.gimbal_state==GIMBAL_FOLD)
// 		{
// 			if (fabs(GIMBAL.big_yaw_target - INS.Yaw) <= 5)
// 			{
// 				GIMBAL.IF_DT_OVER = 1;			
// 			}
// 			else if (fabs(GIMBAL.big_yaw_target - INS.Yaw) > 5)
// 			{
// 				GIMBAL.IF_DT_OVER = 0;
// 				mode.chassis_state=CHASSIS_IDLE;
// 			}
// 		}
		
// 	}
		
	
	
// }

// void u_turn()
// {
	
// 	if(mode.gimbal_state==GIMBAL_NORMAL)
// 	{
// 		if(GIMBAL.IF_DT == 1 && GIMBAL.IF_DT_OVER == 0)//触发掉头
// 		{
// 			GIMBAL.u_turn_cnt[0]=GIMBAL.u_turn_cnt[1]=GIMBAL.u_turn_cnt[2]=GIMBAL.u_turn_cnt[3]=1;			
// 			CHASSIS.front_set_num ^= 1;
// 			mode.chassis_state=CHASSIS_IDLE;
// 			GIMBAL.u_turn_index=0;			
// 		}
// 	}
// 	else if(mode.gimbal_state==GIMBAL_FOLD)
// 	{
// 		if(GIMBAL.IF_DT == 1 && GIMBAL.IF_DT_OVER == 0)//触发掉头
// 		{
// 			GIMBAL.big_yaw_target+=180.0f;
// 			CHASSIS.front_set_num ^= 1;
// 			mode.chassis_state=CHASSIS_IDLE;
// 		}
// 	}

// 	u_turn_over();
// }

int Get_Sign(float a)
{
	int x=(a<0)?(-1):1;
	return x;
}


float tq_limit(float tq)
{
	if(tq>7.5f)
		tq=7.5f;
	if(tq<-7.5f)
		tq=-7.5f;

	return tq;
}
float Modeling_Parameters_cacl(Modeling_Parameters_t Modeling_Parameters)
{
	Modeling_Parameters.target_tq = Modeling_Parameters.Inertia*Modeling_Parameters.target_acc
                                      +Modeling_Parameters.Viscosity_coefficient*Modeling_Parameters.target_vel
                                      //+Modeling_Parameters.Gravity*sin(yaw_vision_set)
                                      +Modeling_Parameters.F_Coulomb*Get_Sign(Modeling_Parameters.target_vel);
	Modeling_Parameters.target_tq = tq_limit(Modeling_Parameters.target_tq);
	
	return Modeling_Parameters.target_tq;
}

/**
 * @brief 过零处理
 * @note  
 * @param
 */
float zero_180(float angle)
{
	if(angle>180.0f)
		angle-=360.0f;
	else if(angle<-180.0f)
		angle+=360.0f;

	return angle;
}
/**
 * @brief 记录折叠电机编码器位置
 * @note  小yaw
 * @param
 */

float record_small_yaw_pos()
{
	return damiao_yaw.Angle;
} 

/**
 * @brief 记录折叠电机编码器位置
 * @note  pitch
 * @param
 */

float record_big_pitch_pos()
{
	return big_pitch.Angle;
} 

/**
 * @brief 折叠和升起完成判断
 * @note  大pitch
 * @param
 */
void fold_state_judge()
{
	if(fabs(big_pitch.POS-FOLD_BIG_PITCH_ANGLE)<0.05f)
		GIMBAL.down_over=1;
	else
		GIMBAL.down_over=0;

	if(fabs(big_pitch.POS-NORMAL_BIG_PITCH_ANGLE<0.05f))
		GIMBAL.rise_over=1;
	else
		GIMBAL.rise_over=0;
}
