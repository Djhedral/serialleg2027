/*
 ******************************************************************************
 * @file    pid.h
 * @brief   PID、跟踪微分器（TD/LTD）、二阶跟踪器、滑窗滤波的数据结构与接口。
 *
 * 这里只有"算法的壳"，实现在 pid.c：
 *   pid_t            一组 PID 参数 + 运行时状态（上一次偏差、积分累加、输出）
 *   TD               跟踪微分器：把突变的目标变成平滑斜坡，并给出目标速度
 *   LTD              上面那个的线性版本，参数更少、更好调
 *   TD_second_order  二阶离散跟踪器，用 A/B 系数递推
 *   SlidingWindowFilter 滑窗加权滤波，用来抹平抖动
 *
 * 单位提醒：这些结构体不关心物理单位，但 kp/ki/kd 的取值和"调用周期"绑定，
 * 现在整个工程按 1 ms 调用一次来配参数，改周期必须重调。
 ******************************************************************************
 */
#ifndef _PID_H_
#define _PID_H_

#include <stdint.h>
#include "data_process.h"

typedef struct {
	/**
	* \brief pid parameters
	*/
	float kp, ki, kd;
	
	/**
	* \brief errors
	*/
	float cur_error, last_error, sum_error;
	
	/**
	* \brief pid output
	*/
	float output;
	
	/**
	* \brief Constrain parameters
	*/
	float sum_error_max, output_max;
} pid_t;
typedef struct
{
	float input;
	/*信号一阶及二阶跟踪量*/
	float x1;
	float x2;

	/*系统参数*/
	float r;//速度因子--值越大，逼近速度越快，信号更趋近于真实曲线，有棱有角，取决于受控对象能否承受
	float h;//积分步长，即运行周期
	uint8_t N;//积分步长扩大系数，用于增大h，减少震荡，一般N*h增大，能适当抑制噪声
	/*处理周期信号的上下限*/
	float min;
	float max;
}
TD;
typedef struct
{
	float A[4];
	float B[2];
	float x1;
	float x2;
	float x1_next;
	float x2_next;
	float input;
	float min;
	float max;
}
TD_second_order;
typedef struct
{
	float input;
	/*信号一阶及二阶跟踪量*/
	float x1;
	float x2;

	/*系统参数*/
	float r;//速度因子--值越大，逼近速度越快，信号更趋近于真实曲线，有棱有角，取决于受控对象能否承受
	float h;//积分步长，即运行周期
	float min;
	float max;
	uint32_t cnt;
}LTD;
typedef struct
{
    uint8_t last_data_num;
    float* const k;//sum of k_i equal to 1 essentially
	float* const last_data;
}SlidingWindowFilter;
float SlidingWindowFilterFilterUpdate(SlidingWindowFilter *filter, float input);
void TD_second_order_init(TD_second_order* td,float buffer_A[4],float buffer_B[2],float min,float max);
void TDUpdate_second_order(TD_second_order *td,float target);
static float fhan(float x1, float x2, float r, float h);
void TDInitialize(TD* td, float r, float h0, float N, float min, float max);
void TDUpdate(TD* td, float target);
void TDUpdate_pid(TD* td,float target,float feedback);
void LTDUpdate(LTD* ltd, float target);
void LTDInitialize(LTD* ltd, float r, float h, float min, float max);
/**
* \brief PID initialize
* \param[in] pid PID struct to be initialized
* \param[in] kp Proportional coefficient
* \param[in] ki Integral coefficient
* \param[in] kd Derivative coefficient
* \param[in] sum_error_max Maximum value of the integral term
* \param[in] output_max Maximum value of the output
*/
void pid_initialize(pid_t *const pid, float kp, float ki, float kd, float sum_error_max, float output_max);

/**
* \brief Compute pid output
* \param[in] pid The  pid struct to be updated
* \param[in] error Calculated error of the control system (target - feedback)
* \return Control output
*/

float pid_update(pid_t *const pid, const float error);
/**
* \brief Compute pid output
* \param[in] pid The  pid struct to be updated
* \param[in] error Calculated error of the control system (target - feedback)
* \param[in] error_w Calculated error's derivative of the control system d(target - feedback)/dt
* \return Control output
*/
float pid_update_extd(pid_t *const pid, const float error, const float error_w);
//--------------------------
// 这坨shit我就tm留这了,共勉orz
//--------------------------
// float pid_angle_update(pid_t *const pid, float target, float feedback);
 float pid_update_td(pid_t *pid, TD *td, float target, float feedback);
 void TDUpdate_kd(TD* td, float target,float feedback);
 float pid_update_L0(pid_t *const pid, const float error);
#endif
