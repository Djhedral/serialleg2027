/*
 * @Author: Ronels LYZ01315@163.com
 * @Date: 2022-11-21 18:47:26
 * @LastEditors: Ronels LYZ01315@163.com
 * @LastEditTime: 2022-11-22 20:32:56
 * @FilePath: \legged\legged_wheel\User\Controller\Src\pid.c
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/*
 ******************************************************************************
 * @file    pid.c
 * @brief   PID、跟踪微分器（TD/LTD）、滑窗滤波这些"控制小工具"的实现。
 *
 * 这个文件装的是通用的算法积木，本身不知道机器人长什么样：
 *   - PID       ：有偏差就按 P、I、D 三项算输出，用来稳住一个量（轮速、腿力、roll 角）
 *   - TD/LTD    ：给"目标值"做一次平滑，让它不要突变，同时顺手给出目标的速度
 *                 （比如目标腿长从 0.2 m 一下跳到 0.3 m，TD 会把它变成一条斜坡）
 *   - fhan/Fal  ：TD 内部用的两个小函数，负责"冲得又快又不超调"
 *   - 滑窗滤波  ：几拍数据加权平均，抹掉抖动
 *
 * 谁在用：task_control_core.c 里创建具体的 PID/TD 实例（轮力矩环、腿长环、roll 环）。
 * 注意：这些函数都不带 dt 参数，默认按 1 ms 控制周期调一次，改控制周期要重算参数。
 ******************************************************************************
 */
#include "pid.h"
/* 平方、立方、符号函数三个小宏。坑：写宏时没加括号，
   所以只能传单个变量（square(a+b) 会被展开成 a+b*a+b），下面都按单变量使用 */
#define square(x) x*x
#define cube(x) x*x*x
/* 符号函数：|x|<1e-6 时返回 0，大于 0 返回 1，小于 0 返回 -1（用来避开 0 附近的抖动） */
#define fsgn(x) ( (fabs(x)<1e-6) ? 0:(0<x)-(x<0) )
/**
* \brief pid initialize
* \param[in] pid PID struct to be initialized
* \param[in] kp Proportional coefficient
* \param[in] ki Integral coefficient
* \param[in] kd Derivative coefficient
* \param[in] sum_error_max Maximum value of the integral term
* \param[in] output_max Maximum value of the output
*/
void pid_initialize(pid_t *const pid, float kp, float ki, float kd, float sum_error_max, float output_max)
{
	/* 说明：kp/ki/kd 直接决定"反应有多猛、积分修得多快、阻尼有多大"；
	   sum_error_max 是积分累加的上限（防止长期偏差把积分撑爆，俗称积分饱和）；
	   output_max 是输出上限（比如力矩最大只能给多少），超了会在这里被削掉 */
	//< pid parameters
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
	
	//< clear buffers
	pid->cur_error = 0;
	pid->last_error = 0;
	pid->sum_error = 0;
	
	//< constrain parameters
	pid->sum_error_max = sum_error_max;
	pid->output_max = output_max;
}
/* 线性跟踪微分器（LTD）初始化：只有速度因子 r 和步长 h 两个旋钮，
   r 越大追得越快、但越容易冲过头；h 就是一个控制周期（这里按 1 ms 的调用节奏给） */
void LTDInitialize(LTD* ltd, float r, float h, float min, float max)
{ 
	ltd->r = r;
	ltd->min = min;
	ltd->max = max;
	ltd->h = h;
}
// /**
// * \brief Compute pid output
// * \param[in] pid The  pid struct to be updated
// * \param[in] target Expectation value of the control system
// * \param[in] feedback Estimated value (e.x. sensors) of the control system
// * \return Control output
// */
// inline float pid_update(pid_t *const pid, const float target, const float feedback)
// {
// 	pid->last_error = pid->cur_error;
// 	pid->cur_error = target - feedback;
// 	pid->sum_error += pid->cur_error;
// 	pid->sum_error = Limiter(pid->sum_error, pid->sum_error_max);
// 	pid->output = pid->kp * pid->cur_error +\
// 								pid->ki * pid->sum_error +\
// 								pid->kd * (pid->cur_error - pid->last_error);
// 	return pid->output = Limiter(pid->output, pid->output_max);
// }
/**
* \brief Compute pid output
* \param[in] pid The  pid struct to be updated
* \param[in] error Calculated error of the control system (target - feedback)
* \param[in] error_w Calculated error's derivative of the control system d(target - feedback)/dt
* \return Control output
*/
inline float pid_update_extd(pid_t *const pid, const float error, const float error_w){
	/* 和下面的 pid_update 几乎一样，区别是：D 项不用"两次误差相减"去估，
	   而是直接吃调用者算好的误差变化率 error_w（更干净，不会被噪声放大）。
	   典型用法：error = 角速度误差，error_w = 角加速度/给定加速度 */
	pid->cur_error = error;

	return pid->output = error_w * pid->kd + pid_update(pid, error);
}

/**
* \brief Compute pid output
* \param[in] pid The  pid struct to be updated
* \param[in] error Calculated error of the control system (target - feedback)
* \return Control output
*/

inline float pid_update(pid_t *const pid, const float error)
{
	/* 标准位置式 PID：
	     P 项 = kp × 当前偏差
	     I 项 = ki × 历史偏差累加（先限幅，防止越积越大）
	     D 项 = kd × (本次偏差 − 上次偏差)，相当于"偏差变化得多快"
	   注意 D 项没有乘 dt，所以 kd 的取值范围和 1 ms 的调用周期是绑定的，改周期要重调 */
	pid->last_error = pid->cur_error;
	pid->cur_error = error;
	pid->sum_error += pid->cur_error;
	pid->sum_error = Limiter(pid->sum_error, pid->sum_error_max);
	pid->output = pid->kp * pid->cur_error +\
								pid->ki * pid->sum_error +\
								pid->kd * (pid->cur_error - pid->last_error);
	return pid->output = Limiter(pid->output, pid->output_max);
}
float pid_update_L0(pid_t *const pid, const float error)
{
	/* 腿长专用的 PID：和 pid_update 的区别只在积分项——
	   只有偏差小于 0.10 m 时才累加积分，否则把积分清零。
	   原因：腿长被卡住/踹到地面时偏差会很大，这时候还继续积分，等脱困后会
	   "憋"出一个巨大的补偿量把车顶飞；所以大偏差时宁可不积分 */
	pid->last_error = pid->cur_error;
	pid->cur_error = error;
	if(fabs(error) < 0.10)
		pid->sum_error += pid->cur_error;
	else
		pid->sum_error = 0;
	pid->sum_error = Limiter(pid->sum_error, pid->sum_error_max);
	pid->output = pid->kp * pid->cur_error +\
								pid->ki * pid->sum_error +\
								pid->kd * (pid->cur_error - pid->last_error);
	return pid->output = Limiter(pid->output, pid->output_max);
}

/* 最速跟踪函数（教科书里叫 fhan，这里不用记名字）：
   给定"现在离目标差多少(x1)、现在跑多快(x2)"，算出这一步该给多大的加速度，
   目标是最快追上、又不允许甩过头。下面那串 d/a0/a1/a2/sy/sa 是现成结论，
   不需要逐行推导，只要知道两个旋钮：
     r 越大  追得越猛（但更容易抖）
     h 越大  步子越大（相当于更强地压噪声，但会变迟钝） */
static float fhan(float x1, float x2, float r, float h)
{
	float d, a0, y, a1, a2, sy, a, sa;	
	d  = r * square(h);
	a0 = h * x2;
	y  = x1 + a0;
	a1 = sqrt(d * (d + 8 * fabs(y)));
	a2 = a0 + fsgn(y) * (a1 - d) / 2.0f;
	sy = (fsgn(y + d) - fsgn(y - d)) / 2.0f;
	a = (a0 + y - a2) * sy + a2;
	sa = (fsgn(a + d) - fsgn(a - d)) / 2.0f;
	return -r * (a / (1.0f * d) - fsgn(a)) * sa - r * fsgn(a);
}

/**
  * @brief  非线性fal函数
  * @retval float 
  * @note y = e / delta^(1-alpha) when fabs(e) < fabs(delta)
  * 	  y = sign(e) * fabs(e)^alpha when fabs(e) > fabs(delta)
  */
float Fal(float e, float alpha, float delta)
{
	if (fabs(e) <= fabs(delta))
		return e / powf(fabs(delta), 1 - alpha);
	else
		return fsgn(e) * powf(fabs(e), alpha);
}

/**
 * @brief TD微分器初始化
 * @param [0]TD结构体
 * @param [1]速度因子
 * @param [2]积分步长
 * @param [3]积分步长扩大系数
 * @param [4]周期信号下限
 * @param [5]周期信号上限
 * @retval void
 * @note 若处理非周期信号，设置上下限均为0 
 */
void TDInitialize(TD* td, float r, float h0, float N, float min, float max)
{
	/* 这里故意把步长放大成 h0×N：步长越大，跟踪越"钝"，对传感器噪声越不敏感。
	   若处理的是角度这种周期性信号，就把 min/max 设成 -180/180 之类，
	   函数内部会用 angle_limit 处理跨界；非周期信号则把 min 和 max 设成相等即可 */
	td->h = h0 * N;
	td->r = r;
	td->max = max;
	td->min = min;
}

/**
 * @brief TD微分器计算
 * @param [0]TD结构体
 * @param [1]目标量
 * @retval void
 */
void TDUpdate(TD* td, float target)
{
	/* 每拍调用一次：td->x1 就是"平滑后的目标值"，td->x2 是它的变化速度。
	   目标突变时，x1 会沿着一条斜坡追过去，所以下游拿到的给定值不会跳变。 */
	float x1_delta = td->x1 - target;
	if(td->min != td->max)
		x1_delta = angle_limit(x1_delta, td->min, td->max);
	
	td->x1 += td->h * td->x2;
	td->x2 += td->h * fhan(x1_delta, td->x2, td->r, td->h);
	
	if(td->min != td->max)
		td->x1 = angle_limit(td->x1, td->min, td->max);	
}
float limiter(float input, float min, float max);
void LTDUpdate(LTD* ltd, float target)
{
	/* 和 TDUpdate 是一对，区别是这里用线性公式（不是 fhan），参数更少、更好调，
	   缺点是响应形状没 TD 那么"利落"。输出同样是 x1（平滑后的目标）与 x2（变化速度）。 */
	float x1_delta = ltd->x1 - target;
	//ltd->h = DWT_GetDeltaT(&ltd->cnt);
	if(ltd->min != ltd->max)
		x1_delta = angle_limit(x1_delta, ltd->min, ltd->max);
	
	ltd->x1 += ltd->h * ltd->x2;
	ltd->x2 += ltd->h * (- 2  * ltd->r * ltd->x2 - ltd->r * ltd->r * x1_delta);
	
	if(ltd->min != ltd->max)
		ltd->x1 = angle_limit(ltd->x1, ltd->min, ltd->max);	
}

/* 二阶跟踪器的初始化：A（4 个数）和 B（2 个数）是事先设计好的递推系数，
   一般由 MATLAB 按想要的响应算出来再填进来；min/max 只在处理角度量时才需要设置 */
void TD_second_order_init(TD_second_order* td,float buffer_A[4],float buffer_B[2],float min,float max)
{
	for(int i=0;i<4;i++)
		td->A[i]=buffer_A[i];
	for(int i=0;i<2;i++)
		td->B[i]=buffer_B[i];
	td->min=min;
	td->max=max;
}
void TDUpdate_second_order(TD_second_order *td,float target)
{
	/* 二阶离散跟踪：用 A/B 两组系数把"上一拍的状态"推到"这一拍"，本质是个两状态递推。
	   下面那句 if(fabs(x2)>250) x2=0 是防发散保护：速度算出离谱大的值时直接清零，
	   否则一旦数值炸开就再也回不来（调试时如果发现速度被莫名清零，先怀疑这个门限）。 */
	td->input=target;
	td->x1_next=td->A[0]*td->x1+td->A[1]*td->x2+td->B[0]*td->input;
	td->x2_next=td->A[2]*td->x1+td->A[3]*td->x2+td->B[1]*td->input;
	td->x1=td->x1_next;
	td->x2=td->x2_next;
	if(fabs(td->x2)>250)
		td->x2=0;
	if(td->min != td->max)
		td->x1 = angle_limit(td->x1, td->min, td->max);
}
void TDUpdate_kd(TD* td, float target,float feedback)
{
	/* 用法上和 TDUpdate 一样，只是把"反馈量"折进偏差里先扣掉：
	   这样 TD 跟的是"目标 − 反馈"，拿到的 x2 已经是误差的变化速度，可以直接当 D 项用。 */
	float x1_delta = td->x1 - target+feedback;
	if(td->min != td->max)
		x1_delta = angle_limit(x1_delta, td->min, td->max);
	
	td->x1 += td->h * td->x2;
	td->x2 += td->h * fhan(x1_delta, td->x2, td->r, td->h);
	
	if(td->min != td->max)
		td->x1 = angle_limit(td->x1, td->min, td->max);	

}
/* 用跟踪器的输出当 PID 输入：偏差和偏差变化速度都来自 TD（已经是平滑过的），
   所以即使给定值突变，输出也不会跳，适合"给一个突然的腿长/速度目标"这种场景 */
inline float pid_update_td(pid_t *pid, TD *td, float target, float feedback) {
    TDUpdate_kd(td, target,feedback); 
    float error = td->x1; 
    float derivative = td->x2;      
    pid->sum_error += error;
    pid->sum_error = Limiter(pid->sum_error, pid->sum_error_max);
    
    pid->output = pid->kp * error 
                + pid->ki * pid->sum_error 
                + pid->kd * derivative; 
    
    return pid->output = Limiter(pid->output, pid->output_max);
}
/* 最简单的限幅：把值夹在 [min, max] 之间。
   注意它和 data_process.c 里的 Limiter 宏是两套东西，写法不同但作用一样，
   这个版本是函数，调试时能打断点，所以有些地方特意用它 */
float limiter(float input, float min, float max)
{
	if(input > max)
		return max;
	else if(input < min)
		return min;
	else
		return input;
}
//--------------------------
// 这坨shit我就tm留这了,共勉orz
//--------------------------
// float pid_angle_update(pid_t *const pid, const float target, const float feedback)
// {
// 	pid->last_error = pid->cur_error;
// 	pid->cur_error = target - feedback;
// 	while(pid->cur_error > 180)
// 		pid->cur_error -= 360;
// 	while(pid->cur_error < -180)
// 		pid->cur_error += 360;
// 	pid->sum_error += pid->cur_error;
// 	pid->sum_error = Limiter(pid->sum_error, pid->sum_error_max);
// 	pid->output = pid->kp * pid->cur_error +\
// 								pid->ki * pid->sum_error +\
// 								pid->kd * (pid->cur_error - pid->last_error);
// 	return pid->output = Limiter(pid->output, pid->output_max);
// }
/// @brief 滑窗滤波计算更新
/// @param filter 
/// @param input 当前原始数据输入
/// @return 滤波加权后的值
/* 滑窗滤波：把最近几拍的输出按权重 k 再加权平均，用来抹掉高频抖动。
   下标 0 是当前输入，1..N 是历史；算完再把历史整体往后挪一格。
   权重 k 之和理论上等于 1（这样平均值不会放大也不会缩小），改权重时注意别破坏这个性质。 */
float SlidingWindowFilterFilterUpdate(SlidingWindowFilter* filter, float input)
{
	float current_output = 0;
	//calc last weighted value
	for(int i = filter->last_data_num - 1; i >= 0; i--)
		current_output += filter->last_data[i] * filter->k[i + 1];

	//add current weighted value
	current_output += filter->k[0] * input;

	//shift value
	for(int i = filter->last_data_num - 1; i > 0; i--)
		filter->last_data[i] = filter->last_data[i-1];
	filter->last_data[0] = current_output;
	
	return filter->last_data[0];
}

