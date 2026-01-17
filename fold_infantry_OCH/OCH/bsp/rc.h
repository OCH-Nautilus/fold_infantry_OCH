
#ifndef RC_H
#define RC_H


extern void remote_control_init(void);

#include "struct_typedef.h"
#include "usart.h"
#define deadband_limit(input, output, dealine)          \
   {                                                    \
       if ((input) > (dealine) || (input) < -(dealine)) \
       {                                                \
           (output) = (input);                          \
       }                                                \
       else                                             \
       {                                                \
           (output) = 0;                                \
       }                                                \
   }


#define SBUS_RX_BUF_NUM 36u

#define RC_FRAME_LENGTH 18u

#define RC_CH_VALUE_MIN         ((uint16_t)364)
#define RC_CH_VALUE_OFFSET      ((uint16_t)1024)
#define RC_CH_VALUE_MAX         ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)
#define switch_is_down(s)       (s == RC_SW_DOWN)
#define switch_is_mid(s)        (s == RC_SW_MID)
#define switch_is_up(s)         (s == RC_SW_UP)
/* ----------------------- PC Key Definition-------------------------------- */
#define KEY_PRESSED_OFFSET_W            ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S            ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A            ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D            ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT        ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL         ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q            ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E            ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R            ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F            ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G            ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z            ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X            ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C            ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V            ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B            ((uint16_t)1 << 15)
/* ----------------------- Data Struct ------------------------------------- */

/* ²¦ÂÖ×´Ì¬Ã¶¾Ù */
typedef enum 
{
	ZERO = 0,
	UP_LONG = 1,
	DOWN_LONG  = 2,
	UP_SHORT = 3,
	DOWN_SHORT,
	STOP,
	
}Wheel_State_t;

/* Êó±ê×ó¼ü×´Ì¬Ã¶¾Ù */
typedef enum 
{
	NOP = 0,
	PUSH_SHORT = 1,
	PUSH_LONG  = 2,
	LONG_STOP  = 3,
}KEY_State_t;
typedef  struct
{
  __packed struct
  {
    short ch_r_h;  //ch1
    short ch_r_s;  //ch2
    short ch_l_h;  //ch3
    short ch_l_s;  //ch4
    char s_l;
    char s_r;
    long int wheel;
    Wheel_State_t WHEEL_State;
  } rc;
  __packed struct
  {
    short vx;
    short vy;
    short vz;
    unsigned char press_l;
    unsigned char press_r;
    unsigned char press_r_flag;
    unsigned char press_r_last;
		
    KEY_State_t KEY_L_State;
		KEY_State_t KEY_R_State;
  } mouse;

  __packed struct
  {
    unsigned short v;
    uint8_t W;
    uint8_t S;
    uint8_t A;
    uint8_t D;
    uint8_t Shift;
    uint8_t CTRL;
    uint8_t Q;
    uint8_t E;

    uint8_t R;
    uint8_t F;
    uint8_t G;
    uint8_t z;
    uint8_t x;
    uint8_t C;
    uint8_t V;
    uint8_t B;

    uint8_t last_Z;
    uint8_t last_X;
    uint8_t last_C;
    uint8_t last_V;
    uint8_t last_Ctrl;
    uint8_t last_Q;
    uint8_t last_G;
    uint8_t last_E;
    uint8_t last_F;
    uint8_t last_B;
    uint8_t last_R;

    uint8_t flag_Z;
    uint8_t flag_X;
    uint8_t flag_C;
    uint8_t flag_V;
    uint8_t flag_Ctrl;
    uint8_t flag_Q;
    uint8_t flag_G;
    uint8_t flag_E;
    uint8_t flag_F;
    uint8_t flag_B;
    uint8_t flag_R;
  } keyboard;

} RC_ctrl_t;

static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);
/**
 * @brief ²¦ÂÖ×´Ì¬±æÊ¶
 * @param 
 */
void WHEEL_STATE_Ctrl(void);

/**
 * @brief Êó±ê×ó¼ü×´Ì¬±æÊ¶
 * @param 
 */
void  KEY_STATE_Ctrl(void);
void led_light(void);
extern RC_ctrl_t rc_ctrl;


void USER_USART5_RxHandler(UART_HandleTypeDef *huart);
void MCU_Reset(void);

#endif
