#ifndef __CAN_RECEIVE_H_
#define __CAN_RECEIVE_H_

#include "struct_typedef.h"
#include "fdcan.h"
//#define abs(x) ((x) < 0 ? -(x) : (x))
//#define FORWARD_ECD 3000
#define BEGIN_WZ 3000


#define CHASSIS_CAN hcan1
#define GIMBAL_CAN  hcan2
#define SHOOT_CAN   hcan2

#define P_MIN        -3.141593f // 12.5
#define P_MAX         3.141593f
//#define P_MIN        -10.5f // 12.5
//#define P_MAX         10.5f
#define V_MIN        -30.0f
#define V_MAX         30.0f
#define KP_MIN        0.0f
#define KP_MAX        500.0f
#define KD_MIN        0.0f
#define KD_MAX        5.0f
#define T_MIN        -10.0f
#define T_MAX         10.0f


#define HT_P_MIN -95.5f    // Radians
#define HT_P_MAX 95.5f        
#define HT_V_MIN -45.0f    // Rad/s
#define HT_V_MAX 45.0f
#define HT_KP_MIN 0.0f     // N-m/rad
#define HT_KP_MAX 500.0f
#define HT_KD_MIN 0.0f     // N-m/rad/s
#define HT_KD_MAX 5.0f
#define HT_T_MIN -18.0f
#define HT_T_MAX 18.0f


typedef struct
{
	float C_Vol;	//电容电压
	float C_Power;	//电容输出功率
	float Mode_C;	//电容状态码(198为正常状态，17为c板发送错误）
	float Real_Power;	//实际功率
	float PowerData[4];
}SuperCAp_t;

// 海泰04
typedef struct
{
	int ERR;            //故障类型，8超压、9欠压、A过电流、BMOS过温、C电机线圈过温、D通讯丢失、E过载
	int id;
	
	//转换出的实际值
	float POS_int;
	float POS;	  	    //位置_弧度
	float Angle;		//位置_角度
	float VEL;		    //速度
	float Torque;		//扭矩
	
	//电调传回的值
	uint8_t T_MOS;		//驱动MOS温度
	uint8_t T_Rotor;	//电机内部线圈的平均温度
    
	
	// 中间处理
	float last_pos;     //上一次获取到的位置
	int32_t round_cnt;  //转过的圈数
	float offset_pos;   //补偿位置信息
	
	uint32_t msg_cnt;								//每次接收到一次信息就加一
	uint32_t last_msg_cnt;								//每次接收到一次信息就加一
} HT_motor_measure_t;


// 达妙4310
typedef struct
{
	int ERR;            //故障类型，8超压、9欠压、A过电流、BMOS过温、C电机线圈过温、D通讯丢失、E过载
	
	//转换出的实际值
	float POS_int;      //位置_弧度(正常解法)
	float POS;	  	    //位置_弧度
	float Angle;		//位置_角度
	float VEL;		    //速度
	float Torque;		//扭矩
	//电调传回的值
	uint8_t T_MOS;		//驱动MOS温度
	uint8_t T_Rotor;	//电机内部线圈的平均温度
    //发送的值
    float p_des;        //位置给定
    float v_des;        //速度给定
	
	// 中间处理
	float last_pos;     //上一次获取到的位置
	int32_t round_cnt;  //转过的圈数
	float total_POS;    //旋转总弧度
	float offset_pos;   //补偿位置信息
} DM_motor_measure_t;


typedef struct
{
  // 以下是电机电调直接回传的数据
  int16_t ecd;                    //电机的编码器数值
  int16_t last_ecd;               //上一次电机的编码器数值
  int16_t  speed_rpm;              //电机的转速值
	int16_t  given_current;				 	//电机实际电流
	uint8_t temperate;							 //电机温度

  // 以下是计算出来的电机相关数据 
  int32_t  round_cnt;              //电机旋转的总圈数
  int32_t  total_ecd;              //电机旋转的总编码器数值
  int32_t  total_angle;            //电机旋转的总角度
  int32_t  set_current;						 //电机设定的电流值
	uint32_t msg_cnt;								//每次接收到一次信息就加一
  // 以下电机计算相关数据时的中间变量，可以忽略 
  uint16_t offset_ecd;
} moto_measure_t;

extern moto_measure_t chassis_motor[4];
extern moto_measure_t trigger_motor;//拨弹盘电机
extern DM_motor_measure_t damiao_yaw;
extern DM_motor_measure_t big_pitch;
extern DM_motor_measure_t big_yaw;
extern DM_motor_measure_t damiao_pitch;
extern moto_measure_t frictiongear_l;
extern moto_measure_t frictiongear_r;

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);

static void get_moto_offset(moto_measure_t *ptr, uint8_t data[]);
void encoder_data_handle(moto_measure_t *ptr, uint8_t data[]);

void get_DM4310_moto_measure(DM_motor_measure_t *ptr, uint8_t RXdata[8]);
void HT_Get_Motor_measure(HT_motor_measure_t *measure, uint8_t data[8]);

float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x, float x_min, float x_max, int bits);
float DM4310_P_to_POS(int x_int);

void Save_DM4310_Pos_zero(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range);
void Enable_DM4310_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range);
void Disable_DM4310_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range);
void MIT_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _pos, float _vel, float _KP, float _KD, float _torq);
void Pos_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _pos, float _vel);
void Vel_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _vel);
void DMmotor_Clear_WrongID(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range);

void HT_MIT_ctrl_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range, float _pos, float _vel, float _KP, float _KD, float _torq);
void Save_HT04_Pos_zero(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range);
void Enable_HT04_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range);
void Disable_HT04_motor(FDCAN_HandleTypeDef* hfdcan,uint16_t id_range);

#endif
