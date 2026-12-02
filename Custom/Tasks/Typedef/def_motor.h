/*
 * @file  def_motor.h
 * @brief 电机与超容的"标准反馈格式"定义。
 *
 * 为什么要有这一层：DM8009、M3508、LK 这些电机的原始报文格式各不相同，
 * 驱动层解析完统一塞进 Motor 结构体，上层就不用关心是哪种电机了。
 * 注意下标约定：轮子只有左右两个（WHEEL_LEFT/WHEEL_RIGHT），
 * 髋电机是 4 个（顺序见 task_general.h 的 LF/RF/LB/RB）。
 */
#ifndef _DEF_MOTOR_H_
#define _DEF_MOTOR_H_

#include <stdint.h>
/* 电机健康状态：Online 正常；Offline 一段时间没收到反馈；Jammed 堵转；OverTemp 过温 */
enum MotorStatus
{
	Online = 0,
	Offline,
	Jammed,
	OverTemp
};
/* 所有电机共用的反馈字段：
   torque/speed/angle 是折算到输出轴之后的物理量（单位 N·m / rad/s / rad），
   TimeStamp 用 DWT 计时，FrameCounter 用来判断"多久没更新"，
   temperature 单位摄氏度，status 见上面的枚举 */
typedef struct 
{
	float torque, speed, angle;
	uint32_t TimeStamp;
	uint32_t FrameCounter; 
	int8_t temperature;
	uint32_t status;
}Motor;
/* 云台 yaw 电机（RM6020）的反馈：机械角度/角速度/实测电流 + 温度，
   底盘侧主要用它的机械角来算"云台相对底盘转了多少"，不是本文件的重点 */
typedef struct
{
	Motor Super;
	uint16_t 	FrameCounter;
	int16_t 	Mechanical_Speed;      // 转子转速（原始值，未换算单位）
	int16_t 	Torque_Current_Real;   // 实测转矩电流（原始值）
	int16_t 	Mechanical_Angle;      // 机械角，0..8191 对应 0..360°
	uint8_t 	MotorTemp;	            // 温度(℃)
	float		NeedTorque;            // 上层希望它出的力矩(N·m)
	int16_t		Output;                // 实际下发的电流指令
	uint32_t timestamp;
	enum MotorStatus status;
}RM6020Typedef;
/* 轮电机（M3508/C620）的原始反馈，注意角度是 0..8191 的编码值，
   换算成弧度要乘 2π/8192，速度同理 */
typedef struct
{
	Motor Super;
	uint16_t Mechanical_Angle;      // 编码器值(0..8191)
	int16_t RealSpeed;				// 转速(原始值，rpm 量级)
	int16_t RealCurrent;			// 实测电流(原始值)
}RM3508_Type;
/* 超级电容（缓冲能量）的反馈与调试量。
   前几个是控制真正用的：帧计数、时间戳、输入总功率、电容电压、功率上限、实际功率；
   后面一大堆 debug_* 是超容板自己上报的观测值，只给上位机看曲线用。
   帧格式与语义见 docs/supercap_debug_can.md */
typedef struct
{
	uint16_t frame_counter;
	uint32_t timestamp;
	float input_total_power;
	float cap_volt;
	float power_limit;
	float real_power;
	float debug_in_power;
	float debug_out_power;
	float debug_cap_power;
	float debug_target_cap_power;
	float debug_charge_current;
	float debug_smoothed_charge_current;
	float debug_cap_current;
	float debug_ratio;
	float debug_cloop;
	float debug_vloop;
	float debug_cap_volt;
	uint32_t debug_power_frame_counter;
	uint32_t debug_current_frame_counter;
	uint32_t debug_loop_frame_counter;
	uint32_t debug_power_timestamp;
	uint32_t debug_current_timestamp;
	uint32_t debug_loop_timestamp;
	uint32_t debug_last_id;
	uint8_t debug_loop_mode;
	uint8_t debug_low_side_enabled;
	uint8_t debug_hard_power_loss_latch;
	uint8_t debug_allow_discharge;
	uint8_t debug_tx_fifo_free;
	uint8_t debug_status;
	uint8_t debug_valid_mask;
	uint32_t debug_timestamp;
}SuperCapacity;
/* 减速比与力矩上限：
   M3508REDUCTION      电机自带行星减速箱 19.2:1
   BRANDMAOREDUCTION   额外的同步带/齿轮传动 268/17 ≈ 15.76:1
   MAXTORQUE           折到输出轴的最大力矩 = 20 A × 0.3 N·m/A ÷ 19.2 × 15.76
   （0.3 是 M3508 的转矩常数，20 是最大电流）
   注意：这些是"物理换算"，改机械结构（换同步带轮）就要改这两个数，
   否则力矩前馈和功率估算全会偏。 */
#define WHEEL_LEFT  0
#define WHEEL_RIGHT 1
#define M3508REDUCTION (19.2f)
#define BRANDMAOREDUCTION (268.f / 17.f)
#define MAXTORQUE (20 * 0.3 * BRANDMAOREDUCTION / M3508REDUCTION)

#endif
