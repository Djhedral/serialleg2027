#include "remote_control.h"

uint8_t RCBuffer[2][RC_FRAME_LEN + RC_FRAME_LEN_BACK];    //RC接收双缓冲
rc_receive_data_t rcRecData, rcRecData_last;              //RC接受数据结构体
rc_command_data_t rcCmdData, rcCmdData_last;              //RC指令数据结构体
uint8_t RC_Rx_Mem;                                        //RC串口数据缓冲选择(Memory 0 or 1)

/**
* \brief  遥控器串口初始化
* \param[in] huart 串口句柄    
*/
void rc_receive_initialize(UART_HandleTypeDef *huart)
{
  /**RC Initial**/
    rc_data_initialize();
    rc_start_rec();
} 


/**
 * \brief 遥控器数据初始化 
 */ 
void rc_data_initialize(void)
{
    rcRecData.RCFrameCounter = 0;                          //FrameCounter
                                                                
    RC_Rx_Mem = MEMORYRESET;                                    //BufferSelect
                                                                
    rcRecData.ch0 = RC_CH_VALUE_OFFSET;                    //ch0 offset
    rcRecData.ch1 = RC_CH_VALUE_OFFSET;                    //ch1 offset
    rcRecData.ch2 = RC_CH_VALUE_OFFSET;                    //ch2 offset
    rcRecData.ch3 = RC_CH_VALUE_OFFSET;                    //ch3 offset
    rcRecData.ch4 = RC_CH_VALUE_OFFSET; 
                                                                
    rcRecData.switch_left = RC_SW_UP;                      //switch left offset
    rcRecData.switch_right = RC_SW_UP;                     //switch right offset
                                                                
    rcRecData.mouse.x = MOUSE_SPEED_OFFSET;                //Mouse speed-x
    rcRecData.mouse.y = MOUSE_SPEED_OFFSET;                //Mouse speed-y
    rcRecData.mouse.z = MOUSE_SPEED_OFFSET;                //Mouse speed-z

    rcRecData.mouse.press_left = MOUSE_PRESSED_OFFSET;     //Mouse left button
    rcRecData.mouse.press_right = MOUSE_PRESSED_OFFSET;    //Mouse right button

    rcRecData.key_board.key_code = KEY_OFFSET;             //Key pressed
    
    rcRecData_last = rcRecData;                        //Previous received data
    rcCmdData.level_switchR = RC_SW_UP;                //Switch right
}

/**
 * \brief 封装DMA接收
 */
void rc_start_rec(void){
  HAL_UARTEx_ReceiveToIdle_DMA(&RC_UART, RCBuffer[0], RC_FRAME_LEN + RC_FRAME_LEN_BACK);
  CLEAR_BIT(((DMA_Stream_TypeDef   *)(huart5.hdmarx)->Instance)->CR, DMA_IT_HT);
}
/**
 * \brief 从串口缓冲中读取遥控器原始数据
 */
void rc_raw_data_update(void)
{
  rcRecData_last = rcRecData;
  

    rcRecData.ch0 = (( RCBuffer[0][0]       | (RCBuffer[0][1] << 8)) & 0x07ff);                          // Channel 0
    rcRecData.ch1 = (((RCBuffer[0][1] >> 3) | (RCBuffer[0][2] << 5)) & 0x07ff);                          // Channel 1
    rcRecData.ch2 = (((RCBuffer[0][2] >> 6) | (RCBuffer[0][3] << 2) | (RCBuffer[0][4] << 10)) & 0x07ff); // Channel 2
    rcRecData.ch3 = (((RCBuffer[0][4] >> 1) | (RCBuffer[0][5] << 7)) & 0x07ff);                          // Channel 3
    rcRecData.ch4 = ((RCBuffer[0][16] | (RCBuffer[0][17] << 8)) & 0x07ff);
		
    rcRecData.switch_left  = ((RCBuffer[0][5] >> 4) & 0x000C) >> 2;                                      // Switch left
    rcRecData.switch_right = ((RCBuffer[0][5] >> 4) & 0x0003);                                           // Switch right

    rcRecData.mouse.x = RCBuffer[0][6]  | (RCBuffer[0][7]  << 8);   																			// Mouse X axis
    rcRecData.mouse.y = RCBuffer[0][8]  | (RCBuffer[0][9]  << 8);                                        // Mouse Y axis
    rcRecData.mouse.z = RCBuffer[0][10] | (RCBuffer[0][11] << 8);                                        // Mouse Z axis

    rcRecData.mouse.press_left  = RCBuffer[0][12];                                                       // Mouse Left Pressed
    rcRecData.mouse.press_right = RCBuffer[0][13];                                                       // Mouse Right Pressed
    rcRecData.key_board.key_code = RCBuffer[0][14] | (RCBuffer[0][15] << 8);                             // KeyBoard value

  rcRecData.RCFrameCounter++; //14ms per frame
}

/**
 * \brief 根据遥控器原始数据得到指令
 */
void rc_data_process(void)
{
  rcCmdData_last = rcCmdData;

  rcCmdData.val_ch0 = ChannelVal(RC_CH0);
  rcCmdData.val_ch1 = ChannelVal(RC_CH1);
  rcCmdData.val_ch2 = ChannelVal(RC_CH2);
  rcCmdData.val_ch3 = ChannelVal(RC_CH3);
  rcCmdData.val_ch4 = ChannelVal(RC_CH4);
  rcCmdData.level_switchL = rcRecData.switch_left;
  rcCmdData.level_switchR = rcRecData.switch_right;
	if(rcCmdData.level_switchR == RC_SW_DOWN){
	rcCmdData.PCKeyBoard.level_key_W = KeyVal(KEY_W);
	rcCmdData.PCKeyBoard.level_key_A = KeyVal(KEY_A);
	rcCmdData.PCKeyBoard.level_key_S = KeyVal(KEY_S);
	rcCmdData.PCKeyBoard.level_key_D = KeyVal(KEY_D);
	rcCmdData.PCKeyBoard.level_key_SHIFT = KeyVal(KEY_SHIFT);
	rcCmdData.PCKeyBoard.level_key_CTRL = KeyVal(KEY_CTRL);
	rcCmdData.PCKeyBoard.level_key_Q = KeyVal(KEY_Q);
	rcCmdData.PCKeyBoard.level_key_E = KeyVal(KEY_E);
	rcCmdData.PCKeyBoard.level_key_R = KeyVal(KEY_R);
	rcCmdData.PCKeyBoard.level_key_F = KeyVal(KEY_F);
	rcCmdData.PCKeyBoard.level_key_G = KeyVal(KEY_G);
	rcCmdData.PCKeyBoard.level_key_Z = KeyVal(KEY_Z);
	rcCmdData.PCKeyBoard.level_key_X = KeyVal(KEY_X);
	rcCmdData.PCKeyBoard.level_key_C = KeyVal(KEY_C);
	rcCmdData.PCKeyBoard.level_key_V = KeyVal(KEY_V);
	rcCmdData.PCKeyBoard.level_key_B = KeyVal(KEY_B);
	rcCmdData.press_left = rcRecData.mouse.press_left;
	rcCmdData.press_right = rcRecData.mouse.press_right;
	}
}

/**
  * \brief  获取遥控器拨杆值(相对)
  * \param[in]  rcRecData 遥控器接收原始数据结构体
  * \param[in]  channel_num  拨杆通道标志位 
  * \return 通道拨杆值  -660~660
  */
static int16_t rc_get_channel_val(rc_receive_data_t *rcRecData, uint8_t channel_num)
{
  switch (channel_num)
  {
  case RC_CH0:
    if(abs(((*rcRecData).ch0 - RC_CH_VALUE_OFFSET)) < 10)
      return 0;
    else
      return ((*rcRecData).ch0 - RC_CH_VALUE_OFFSET);
  case RC_CH1:
    if(abs(((*rcRecData).ch1 - RC_CH_VALUE_OFFSET)) < 10)
      return 0;
    else
      return ((*rcRecData).ch1 - RC_CH_VALUE_OFFSET);
  case RC_CH2:
    if(abs(((*rcRecData).ch2 - RC_CH_VALUE_OFFSET)) < 10)
      return 0;
    else
      return ((*rcRecData).ch2 - RC_CH_VALUE_OFFSET);
  case RC_CH3:
    if(abs(((*rcRecData).ch3 - RC_CH_VALUE_OFFSET)) < 10)
      return 0;
    else
      return ((*rcRecData).ch3 - RC_CH_VALUE_OFFSET);
	case RC_CH4:
    if(abs(((*rcRecData).ch4 - RC_CH_VALUE_OFFSET)) < 10)
      return 0;
    else
      return ((*rcRecData).ch4 - RC_CH_VALUE_OFFSET);
  default:
    return RC_CH_VALUE_OFFSET;
  }
}

/**
  * \brief  获取遥控器拨码值
  * \param[in]  switch_num  拨码标志位
  * \return 拨码值(上-1 中-3 下-2)
  */
static uint8_t rc_get_switch_val(rc_receive_data_t *rcRecData, uint8_t switch_num)
{
  switch (switch_num)
  {
  case RC_SW_Right:
    return (*rcRecData).switch_right;
  case RC_SW_Left:
    return (*rcRecData).switch_left;
  default:
    return RC_SW_MID;
  }
}

/**
  * \brief  获取鼠标速度值
  * \param[in] xyz  鼠标轴标识位
  * \return 鼠标速度(32767 ~ -32768)
  */
int16_t rc_get_mouse_speed(rc_receive_data_t *rcRecData, uint8_t xyz)
{
  switch (xyz)
  {
  case MOUSE_X:
    return (*rcRecData).mouse.x;
  case MOUSE_Y:
    return (*rcRecData).mouse.y;
  case MOUSE_Z:
    return (*rcRecData).mouse.z;
  default:
    return MOUSE_SPEED_OFFSET;
  }
}

/**
  * \brief  获取鼠标按键
  * \param[in]  button 鼠标按键标识位
  * \return 相应键位是否按下 0-未按下 1-按下
  */
static uint8_t rc_get_mouse_pressed(rc_receive_data_t *rcRecData, uint8_t button)
{
  switch (button)
  {
  case MOUSE_LEFT:
    return (*rcRecData).mouse.press_left;
  case MOUSE_RIGHT:
    return (*rcRecData).mouse.press_right;
  default:
    return MOUSE_PRESSED_OFFSET;
  }
}

/**
  * \brief  获取键盘按键
  * \param[in]  key 键盘键位标识位
  * \return 相应键位是否按下 0-未按下 1-按下
  */
uint8_t rc_get_keyboard_val(rc_receive_data_t *rcRecData,uint8_t key)
{
  switch (key)
  {
  case KEY_W:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_W)&&1);
  case KEY_S:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_S)&&1);
  case KEY_A:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_A)&&1);
  case KEY_D:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_D)&&1);  
	case KEY_SHIFT:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_SHIFT)&&1);
  case KEY_CTRL:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_CTRL)&&1); 
	case KEY_Q:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_Q)&&1);
  case KEY_E:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_E)&&1);	
	case KEY_R:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_R)&&1);
	case KEY_F:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_F)&&1);
  case KEY_G:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_G)&&1);
  case KEY_Z:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_Z)&&1);
	case KEY_X:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_X)&&1);
	case KEY_C:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_C)&&1);
	case KEY_V:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_V)&&1);
	case KEY_B:
    return (((*rcRecData).key_board.key_code & KEY_PRESSED_OFFSET_B)&&1);
  default:
    return KEY_OFFSET;
  }
}
