#ifndef __REMOTE_CONTROL_H_
#define __REMOTE_CONTROL_H_

#include <stdint.h>
#include "usart.h"
#include "task_general.h"
#include "robot_profile.h"

#define RC_DMA_Rx hdma_usart3_rx
#define RC_UART huart5
#define DISTANCE_UART (*RobotProfile_GetDistanceUart())

#define MEMORY0 0
#define MEMORY1 1
#define MEMORYRESET 2

#define RC_FRAME_LEN        18U         
#define RC_FRAME_LEN_BACK   7U          
#define RC_CH_MAX_RELATIVE 660.0f

#define RC_CH_VALUE_MIN     ((uint16_t)364 )
#define RC_CH_VALUE_OFFSET  ((uint16_t)1024)
#define RC_CH_VALUE_MAX     ((uint16_t)1684)
	
#define RC_CH0    ((uint8_t)0)
#define RC_CH1    ((uint8_t)1)
#define RC_CH2    ((uint8_t)2)
#define RC_CH3    ((uint8_t)3)
#define RC_CH4    ((uint8_t)4)

#define RC_SW_Right ((uint8_t)0)
#define RC_SW_Left  ((uint8_t)1)

enum SW_Status {
			RC_SW_UP = 1,
			RC_SW_DOWN ,
			RC_SW_MID
};
#define MOUSE_X                 ((uint8_t)0)
#define MOUSE_Y                 ((uint8_t)1)
#define MOUSE_Z                 ((uint8_t)2)
		
#define MOUSE_LEFT              ((uint8_t)3)
#define MOUSE_RIGHT             ((uint8_t)4)
	
#define MOUSE_PRESSED_OFFSET    ((uint8_t)0)
#define MOUSE_SPEED_OFFSET      ((uint16_t)0)
	
#define KEY_W         ((uint8_t)0) 
#define KEY_S         ((uint8_t)1)
#define KEY_A         ((uint8_t)2)
#define KEY_D         ((uint8_t)3)
#define KEY_SHIFT     ((uint8_t)4)
#define KEY_CTRL      ((uint8_t)5)
#define KEY_Q         ((uint8_t)6)
#define KEY_E         ((uint8_t)7)
#define KEY_R         ((uint8_t)8)
#define KEY_F         ((uint8_t)9)
#define KEY_G         ((uint8_t)10)
#define KEY_Z         ((uint8_t)11)
#define KEY_X         ((uint8_t)12)
#define KEY_C         ((uint8_t)13)
#define KEY_V         ((uint8_t)14)
#define KEY_B         ((uint8_t)15)
#define KEY_OFFSET    ((uint8_t)0)
	
#define KEY_PRESSED_OFFSET_W        ((uint16_t)0x01 << 0)
#define KEY_PRESSED_OFFSET_S        ((uint16_t)0x01 << 1)
#define KEY_PRESSED_OFFSET_A        ((uint16_t)0x01 << 2)
#define KEY_PRESSED_OFFSET_D        ((uint16_t)0x01 << 3)
#define KEY_PRESSED_OFFSET_SHIFT    ((uint16_t)0x01 << 4)
#define KEY_PRESSED_OFFSET_CTRL     ((uint16_t)0x01 << 5)
#define KEY_PRESSED_OFFSET_Q        ((uint16_t)0x01 << 6)
#define KEY_PRESSED_OFFSET_E        ((uint16_t)0x01 << 7)
#define KEY_PRESSED_OFFSET_R        ((uint16_t)0x01 << 8)
#define KEY_PRESSED_OFFSET_F        ((uint16_t)0x01 << 9)
#define KEY_PRESSED_OFFSET_G        ((uint16_t)0x01 << 10)
#define KEY_PRESSED_OFFSET_Z        ((uint16_t)0x01 << 11)
#define KEY_PRESSED_OFFSET_X        ((uint16_t)0x01 << 12)
#define KEY_PRESSED_OFFSET_C        ((uint16_t)0x01 << 13)
#define KEY_PRESSED_OFFSET_V        ((uint16_t)0x01 << 14)
#define KEY_PRESSED_OFFSET_B        ((uint16_t)0x01 << 15)


/**
 * \brief 遥控器数据结构体
 */
typedef struct
{ 
  uint16_t RCFrameCounter;        
  uint16_t ch0;
  uint16_t ch1;
  uint16_t ch2;
  uint16_t ch3;
  uint16_t ch4;
  uint8_t  switch_left;
  uint8_t  switch_right;

  struct
  {
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t press_left;
    uint8_t press_right;
  } mouse;

  struct
  {
    uint16_t key_code;
  } key_board;
} rc_receive_data_t;

/**
 * \brief 遥控器解读指令结构体 
 */
typedef struct  
{
  unsigned level_switchL : 2;
  unsigned level_switchR : 2;
  unsigned press_left : 2;
	unsigned press_right : 2;
	__PACKED struct{
		unsigned level_key_W : 1;
		unsigned level_key_A : 1;
		unsigned level_key_S : 1;
		unsigned level_key_D : 1;
		unsigned level_key_SHIFT : 1;
		unsigned level_key_CTRL  : 1;
		unsigned level_key_Q : 1;
		unsigned level_key_E : 1;
		
		unsigned level_key_R : 1;
		unsigned level_key_F : 1;
		unsigned level_key_G : 1;
		unsigned level_key_Z : 1;	
		unsigned level_key_X : 1;
		unsigned level_key_C : 1;
		unsigned level_key_V : 1;
		unsigned level_key_B : 1;
	}PCKeyBoard;
  int16_t val_ch0, val_ch1, val_ch2, val_ch3, val_ch4;
	enum SW_Status switchL, switchR, switchLF;
	uint32_t timestamp;
} __PACKED rc_command_data_t;

/**
 * \brief 遥控器串口中断服务函数，在USART1_IRQHandler()中调用
 * \param[in] huart UART控制句柄  
 */ 
void RC_UART_IRQHandler(UART_HandleTypeDef *huart);

/**
* \brief  遥控器串口初始化
* \param[in] huart 串口句柄    
*/
void rc_receive_initialize(UART_HandleTypeDef *huart);

/**
 * \brief 遥控器数据初始化 
 */ 
void rc_data_initialize(void);

/**
 * \brief 从串口缓冲中读取遥控器原始数据
 */
void rc_raw_data_update(void);

/**
 * \brief 根据遥控器原始数据得到指令
 */
void rc_data_process(void);

void rc_start_rec(void);
/**
 * \brief 获取按键是否按下
 * \return 1-按下 0-未按下 
 */
#define KeyVal(key) rc_get_keyboard_val(&rcRecData, key)
#define KeyValLast(key) rc_get_keyboard_val(&rcRecData_last, key)
/**
 * \brief 获取通道相对值
 * \return -660~660 
 */
#define ChannelVal(ch) rc_get_channel_val(&rcRecData, ch)

/**
  * \brief  获取遥控器拨杆值(相对)
  * \param[in]  RC_ReceiveData 遥控器接收原始数据结构体
  * \param[in]  channel_num  拨杆通道标志位 
  * \return 通道拨杆值  -660~660
  */
static int16_t rc_get_channel_val(rc_receive_data_t *RC_ReceiveData,uint8_t channel_num);

/**
  * \brief  获取遥控器拨码值
  * \param[in]  switch_num  拨码标志位
  * \return 拨码值(上-1 中-3 下-2)
  */
static uint8_t rc_get_switch_val(rc_receive_data_t *RC_ReceiveData, uint8_t switch_num);

/**
  * \brief  获取鼠标速度值
  * \param[in] xyz  鼠标轴标识位
  * \return 鼠标速度(32767 ~ -32768)
  */
int16_t rc_get_mouse_speed(rc_receive_data_t *RC_ReceiveData, uint8_t xyz);

/**
  * \brief  获取鼠标按键
  * \param[in]  button 鼠标按键标识位
  * \return 相应键位是否按下 0-未按下 1-按下
  */
static uint8_t rc_get_mouse_pressed(rc_receive_data_t *RC_ReceiveData, uint8_t button);

/**
  * \brief  获取键盘按键
  * \param[in]  key 键盘键位标识位
  * \return 相应键位是否按下 0-未按下 1-按下
  */
uint8_t rc_get_keyboard_val(rc_receive_data_t *RC_ReceiveData,uint8_t key);

extern rc_receive_data_t rcRecData, rcRecData_last; //RC接受数据结构体
extern rc_command_data_t rcCmdData, rcCmdData_last; //RC指令数据结构体

#endif
