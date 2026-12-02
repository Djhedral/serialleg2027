/*
 * @file  def_state.h
 * @brief 状态机 / 板间通信 / 运行标志的数据格式定义。
 *
 * 最需要小心的是 StateRegisterTypedef：它用 #pragma pack(1) + 位域描述"发给云台板的那 8 个字节"，
 * 布局就是线上协议。改字段顺序、改位宽、加字段，都会让上板解析错位，
 * 而编译器不会报错——只会出现"云台收到的键鼠乱跳"。
 * 所以：字段顺序 = 协议顺序，动之前先看 docs/board_comm.md。
 */
#ifndef _DEF_STATE_H_
#define _DEF_STATE_H_

#include <stdint.h>

/**
 * \brief 系统状态结构体（跳跃子状态）
 * \note 这批字段来自更早的跳跃实现，当前主要在用 step/jump_motion，
 *       z_vec/leg_up/leg_down 属于遗留标记，改动前先 grep 使用点。
 */
typedef struct{
   uint8_t is_jump;
   uint8_t shut_contrl;
	 uint8_t count;
	 float z_vec;
	 uint8_t leg_up;
	 uint8_t leg_down;
   uint8_t step;
   uint8_t jump_motion;	
}jump_t;

/* 整车运行标志：这些不是"控制量"，而是各模块互相打招呼用的布尔量 */
typedef struct 
{
    uint8_t stable_flag;            //车体平衡标志位
    uint8_t rst_dis_flag;      			//重置里程计及系统目标distance值标志位
	  uint8_t kalm_flag;              // 卡尔曼是否已收敛/可用
	  uint8_t is_fly_flag;            // 是否处于腾空阶段
	uint8_t rotate;                   // 是否处于小陀螺
	  uint8_t shut_normalcontrol;     // 关闭常规控制输出
	  jump_t jump_s;
	  float task_control_dt;          // 控制周期实测值(s)，由 DWT 算出来
	  uint32_t DWTcount_control;
	  uint8_t turnover_warning;       // 翻倒预警
	  uint8_t turnover_count;
		uint8_t forward;              // 前进方向（跟随云台时用）
		uint8_t no_output; //为1电机不输出
		uint8_t motor_on;             // 电机是否已使能
	uint8_t motor_failure;            // 任一电机离线/故障
}system_state_t;


/* 发给云台板 0x100 帧的载荷（除了 StateRegisterTypedef 之外的那几个字段） */
typedef struct
{
	int16_t	 rc_receive_pitch;
	int16_t	 rc_receive_yaw; 
	uint16_t state_info;
	uint16_t PCKey;
}BoardCommSendTypedef;
/* ---------------------------------------------------------------------------
 * 状态机结构体：用 __packed + 位域把"要发给上板的信息"压成定长字节流。
 * 【协议警告】前 2 个字节就是直接发给云台板的数据，字段顺序/位宽即线上格式：
 *   byte1：W/A/S/D/SHIFT/CTRL/Q/E 八个按键位
 *   byte2：R/F/G/Z/X/C/V/B 八个按键位
 *   byte3：SW_R(2 位，右拨杆)、SW_L(2 位)、鼠标左右键、云台加热、自瞄标志
 *   byte4：机器人 ID
 *   之后才是通道值和鼠标位移（按 pack(1) 紧密排列，所以 sizeof 是被盯着看的）
 * 改这里 = 改协议：上板的解包代码在云台工程里，必须同步改，否则键鼠全乱。
 * ------------------------------------------------------------------------- */
#pragma pack(1)
/**
 * @brief 状态机结构体，使用__packed缩减编码位数
 * @brief 前2bytes直接是发给上板的状态机数据
 */
typedef struct 
{		//byte-1-2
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
		//byte-3
		unsigned SW_R : 2;	//控制模式：保护 遥控器 电脑
		unsigned SW_L : 2; //
		unsigned press_left : 1;
		unsigned press_right : 1;
		unsigned heat : 1;
		unsigned Ai : 1;
		//byte-4
		unsigned robotid : 8;
		int16_t ch0, ch1, ch2, ch3, ch4;
		int16_t mouse_x, mouse_y;		
}StateRegisterTypedef;
/* 底盘 LCD/LED 要显示的腿长档位与避障标志（给 UI 用，不参与控制） */
typedef struct 
{
	uint8_t isAvoid;
	uint8_t Leglength;
}LEDInfo;
#pragma pack()
/* 决策层与估计层之间传腿长目标的临时结构（2 条腿各一个期望值） */
typedef struct
{
   float _d_leg_length_d[2];
}decision_data_t;

#endif
