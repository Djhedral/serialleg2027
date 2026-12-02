/*
 * @file  task_control_internal.h
 * @brief 控制任务私有头文件：控制链的运行时状态、内部函数声明、以及"旧变量名"兼容宏。
 *
 * 只给 Custom/Tasks/Src/task_control*.c 用。里面的宏看起来像全局变量
 * （比如 WheelTorqueInt、powerlimit），其实都是 g_control_runtime 的成员别名，
 * 这样老代码不用改就能继续写 `powerlimit`，新代码则统一收进一个结构体里。
 * 想加控制侧状态，请加进 control_runtime_t 并补一条宏，不要再新增文件级全局变量。
 *
 * 例外：system_d、new_modle、WheelMotor、HipMotor、pSuperCap 是真全局，
 * 因为决策层/估计层也在用，删不得（见文件末尾的 extern）。
 */
#ifndef TASK_CONTROL_INTERNAL_H
#define TASK_CONTROL_INTERNAL_H

#include "task_control.h"
#include "controller.h"
#include "decision.h"
#include "planar5rod.h"
#include "remote_control.h"

/* 力矩 → 电流指令的换算，给 M3508 用：
   先除以 0.3（电机转矩常数 N·m/A）得到电流，再除以 20（电流采样满量程 A）归一化，
   乘 16384 变成 -16384..16384 的整型指令，最后按"电机侧/输出侧减速比"折算。
   也就是说：输入单位是"输出轴上的力矩(N·m)"，输出是直接塞进 CAN 帧的整型电流值。 */
#define TORQUE2CURRENT(x) ((x) / 0.3f / 20.f * 16384 * M3508REDUCTION / BRANDMAOREDUCTION)

/* 控制链路的全部运行期状态。分组说明见各段注释。 */
typedef struct {
    /* 控制器本体：左右两边各一套，都是"一边腿/一边轮"的对应关系 */
    pid_t wheel_torque_int[2];
    pid_t leg_ctrl[2];
    LTD leg_ltd[2];
	  LTD fall_ltd;
    pid_t roll_angle_ctrl;
    /* 每个控制周期算出来的中间结果：4 个髋电机、2 个轮子、左右腿力、髋力矩 */
    float hip_motor_torque[4];
    float wheel_motor_torque[2];
    float leg_force[2];
    float hip_torque[2];
    float wheel_torque[2];
    float spring_gamma;
    float filtered_accel;
    uint8_t up_judge[2];
    int32_t judge_time[2];
    uint8_t uping;
    uint32_t down_rotate_time[2];
    uint8_t always_rotate_judge[2];
    float filtered_phi0_w[2];
    float frontfeed_phi0_w[2];
    /* ---- 功率限制相关（语义见 docs/power_limit_design.md）----
       powerlimit    ：发给超容/底盘的裁判安全功率，不是本机内部允许值
       PowerAllowedW ：本机内部允许使用的功率上限
       PowerActualW  ：超容上报的实测功率，只做观测与标定，不参与闭环 */
    uint16_t powerlimit;
    float actual_power_w;
    float allowed_power_w;
    float buffer_bonus_w;
    float phase_predict_w;
    uint8_t cap_online;
    /* ---- 导航飞坡（哨兵过坡时抬高腿长的临时状态机状态）---- */
    uint8_t navigation_flyslope_active;
    uint8_t navigation_flyslope_peak_reached;
    TickType_t navigation_flyslope_start_tick;
    float task_con;
    float wheel_cmd_applied[2];
    float navigation_flyslope_leg_peak;
    /* ---- 地形 roll 补偿：meas 是实测的横滚差，hat 是滤波后的估计值 ---- */
    float terrain_roll_meas;
    float terrain_roll_hat;
    /* ---- 软限位爬坡保护（默认关闭，见 docs/soft_limit_climb_guard.md）----
       这一组是"监测值 + 触发计数 + 冷却 + 闩锁"，只在启用时才真正投递动作 */
    float soft_limit_climb_swing_abs[2];
    float soft_limit_climb_trigger_rad;
    float soft_limit_climb_support_height_diff_m;
    float soft_limit_climb_support_height_threshold_m;
    uint16_t soft_limit_climb_confirm_ticks;
    uint16_t soft_limit_climb_cooldown_ticks;
    uint32_t soft_limit_climb_trigger_count;
    uint8_t soft_limit_climb_latched;
    uint8_t soft_limit_climb_trigger_side;
    LEDInfo led_info;
} control_runtime_t;

extern control_runtime_t g_control_runtime;
extern lqr_t new_modle;
extern system_d_t system_d;
extern planar_five_rod_t Planar5Rod[2];
extern RM3508_Type WheelMotor[2];
extern Mit_Motor_t HipMotor[4];
extern SuperCapacity const *pSuperCap;
extern uint32_t boost;
extern KalmanFilter_t vWheel;

/* 下面这一整段宏把结构体成员映射成"看起来像全局变量"的旧名字。
   目的：老代码里直接写 powerlimit / LegCtrl 不用改，但实际数据都在 g_control_runtime 里，
   方便调试时在 Watch 里只看一个结构体。新增状态请沿用这个套路，别再写文件级全局变量。 */
#define WheelTorqueInt (g_control_runtime.wheel_torque_int)
#define LegCtrl (g_control_runtime.leg_ctrl)
#define leg_ltd (g_control_runtime.leg_ltd)
#define Fall_ltd (g_control_runtime.fall_ltd)
#define Roll_AngleCtrl (g_control_runtime.roll_angle_ctrl)
#define hipMotorTorque (g_control_runtime.hip_motor_torque)
#define wheelMotorTorque (g_control_runtime.wheel_motor_torque)
#define legForce (g_control_runtime.leg_force)
#define hipTorque (g_control_runtime.hip_torque)
#define wheelTorque (g_control_runtime.wheel_torque)
#define Spring_Gamma (g_control_runtime.spring_gamma)
#define filiter_accel (g_control_runtime.filtered_accel)
#define up_judge (g_control_runtime.up_judge)
#define judge_time (g_control_runtime.judge_time)
#define uping (g_control_runtime.uping)
#define down_rotate_time (g_control_runtime.down_rotate_time)
#define always_rotate_judge (g_control_runtime.always_rotate_judge)
#define flitered_phi0_w (g_control_runtime.filtered_phi0_w)
#define frontfeed_phi0_w (g_control_runtime.frontfeed_phi0_w)
#define powerlimit (g_control_runtime.powerlimit)
#define PowerActualW (g_control_runtime.actual_power_w)
#define PowerAllowedW (g_control_runtime.allowed_power_w)
#define PowerBufferBonusW (g_control_runtime.buffer_bonus_w)
#define PowerPhasePredictW (g_control_runtime.phase_predict_w)
#define PowerCapOnline (g_control_runtime.cap_online)
#define NavigationFlySlopeActive (g_control_runtime.navigation_flyslope_active)
#define NavigationFlySlopePeakReached (g_control_runtime.navigation_flyslope_peak_reached)
#define NavigationFlySlopeStartTick (g_control_runtime.navigation_flyslope_start_tick)
#define TaskCon (g_control_runtime.task_con)
#define WheelCmdApplied (g_control_runtime.wheel_cmd_applied)
#define NavigationFlySlopeLegPeak (g_control_runtime.navigation_flyslope_leg_peak)
#define TerrainRollMeas (g_control_runtime.terrain_roll_meas)
#define TerrainRollHat (g_control_runtime.terrain_roll_hat)
#define SoftLimitClimbSwingAbs (g_control_runtime.soft_limit_climb_swing_abs)
#define SoftLimitClimbTriggerRad (g_control_runtime.soft_limit_climb_trigger_rad)
#define SoftLimitClimbSupportHeightDiffM (g_control_runtime.soft_limit_climb_support_height_diff_m)
#define SoftLimitClimbSupportHeightThresholdM (g_control_runtime.soft_limit_climb_support_height_threshold_m)
#define SoftLimitClimbConfirmTicks (g_control_runtime.soft_limit_climb_confirm_ticks)
#define SoftLimitClimbCooldownTicks (g_control_runtime.soft_limit_climb_cooldown_ticks)
#define SoftLimitClimbTriggerCount (g_control_runtime.soft_limit_climb_trigger_count)
#define SoftLimitClimbLatched (g_control_runtime.soft_limit_climb_latched)
#define SoftLimitClimbTriggerSide (g_control_runtime.soft_limit_climb_trigger_side)
#define LedInfo (g_control_runtime.led_info)

void controller_initialize(void);
void motor_initialize(void);
void system_estimate(void);
void system_update(void);
void control_debug_transmit(void);
void system_output(void);
void navigation_flyslope_update(void);
void navigation_flyslope_request(void);
void Motor_off(void);
void VEL_Output(void);
void PolyDataVerify(void);
void power_limit(void);
float MaxTorque(float rpm);
uint32_t isTorqueOverLimit(float *u);
float peak_power_estimate(void);
float ChassisPriorPowerCalc(void);
float TargetPeakPowerPredict(float vel_now, float vel_target);
void control_update_led(void);

#endif

