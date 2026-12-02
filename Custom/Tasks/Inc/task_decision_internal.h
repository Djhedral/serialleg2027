/*
 * @file  task_decision_internal.h
 * @brief 决策任务私有头文件：决策链的运行期状态、内部函数声明、"旧变量名"兼容宏。
 *
 * 只给 Custom/Tasks/Src/task_decision*.c 用。和 task_control_internal.h 一个套路：
 * 宏看起来像全局变量，其实是 g_decision_runtime 的成员别名。
 *
 * 它 include 了 task_control_internal.h 是有意的：决策侧要读 system_d、pSuperCap 这些
 * 控制侧共享符号。这也意味着改控制侧私有头会波及决策侧，动之前想清楚。
 */
#ifndef TASK_DECISION_INTERNAL_H
#define TASK_DECISION_INTERNAL_H

#include "task_decision.h"
#include "decision.h"
#include "task_control_internal.h"

struct Class1;

/* 边沿检测：把"按键/拨杆当前值 + 上一次值"变成"这一拍是不是刚按下/刚松开"。
   UPTRIG  = 上次是松、这次是按下（上升沿）
   DOWNTRIG= 上次是按下、这次是松（下降沿） */
#define UPTRIG(now, last) ((now == TRUE) && (last == FALSE))
#define DOWNTRIG(now, last) ((now == FALSE) && (last == TRUE))
#define KEY_UPTRIG(key) UPTRIG(KeyVal(key), KeyValLast(key))
#define KEY_DOWNTRIG(key) DOWNTRIG(KeyVal(key), KeyValLast(key))
/* 按当前控制模式二选一执行：PC 模式跑 funPC，其它模式跑 funNORMAL。
   用宏包一层是为了让调用点能写成"一句话写两种模式"，避免到处复制 if。 */
#define NORMAL_PC(funNORMAL, funPC)                    \
    switch (Class1_inst.ctrl_mode) {                  \
        case CTRL_PC:                                 \
            funPC;                                    \
            break;                                    \
        default:                                      \
            funNORMAL;                                \
            break;                                    \
    }

/* 决策侧运行期状态：输入滤波/斜坡、速度目标流水线、小陀螺等模式切换的临时标志。
   数据流大致是：遥控原始值 → filter_input_* 滤波 → ramp_* 限斜率 → vel_* 目标 → 写进 system_d */
typedef struct {
    smooth_filter_t filter_input_ad;
    smooth_filter_t filter_input_ws;
    smooth_filter_t filter_input_c;
    smooth_filter_t filter_input_adyaw;
    ramp_function_source_t ramp_ws;
    ramp_function_source_t ramp_c;
    ramp_function_source_t ramp_adyaw;
    float vel_request_raw;
    float vel_limit_applied;
    float vel_target_final;
    uint8_t boost_flag;
    TickType_t boost_time;
    TickType_t c_wake_time;
    TickType_t rotate_exit_front_hold_start;
    float ad_yaw;
    float phase_com;
    uint8_t rotate_exit_front_hold_active;
    uint8_t rotate_enter_pending;
    uint8_t effective_switchr;
} decision_runtime_t;

extern decision_runtime_t g_decision_runtime;
extern StateRegisterTypedef StateMachine;
extern BoardCommSendTypedef BoardCommSend;
extern system_state_t SystemState;
extern int16_t send_speed;
extern float distance_jump;

/* 宏别名段的说明同 task_control_internal.h：看起来是全局变量，实际是结构体成员。 */
#define Filter_InputAD (g_decision_runtime.filter_input_ad)
#define Filter_InputWS (g_decision_runtime.filter_input_ws)
#define Filter_InputC (g_decision_runtime.filter_input_c)
#define Filter_InputADyaw (g_decision_runtime.filter_input_adyaw)
#define Ramp_WS (g_decision_runtime.ramp_ws)
#define Ramp_C (g_decision_runtime.ramp_c)
#define Ramp_ADYaw (g_decision_runtime.ramp_adyaw)
#define vel_request_raw (g_decision_runtime.vel_request_raw)
#define vel_limit_applied (g_decision_runtime.vel_limit_applied)
#define vel_target_final (g_decision_runtime.vel_target_final)
#define boost_flag (g_decision_runtime.boost_flag)
#define boost_time (g_decision_runtime.boost_time)
#define C_WakeTime (g_decision_runtime.c_wake_time)
#define rotate_exit_front_hold_start (g_decision_runtime.rotate_exit_front_hold_start)
#define ADYaw (g_decision_runtime.ad_yaw)
#define phase_com (g_decision_runtime.phase_com)
#define rotate_exit_front_hold_active (g_decision_runtime.rotate_exit_front_hold_active)
#define RotateEnterPending (g_decision_runtime.rotate_enter_pending)
#define EffectiveSwitchR (g_decision_runtime.effective_switchr)

void decision_runtime_initialize(void);
void Class1_handler(rc_command_data_t *const cmd, StateRegisterTypedef *const Sm);
void switch_high_mid(uint8_t key);
void switch_mid_low(uint8_t key);
void switch_mid_safe(uint8_t key);
void action_queue_clear(struct Class1 *me);
uint8_t action_queue_push(struct Class1 *me, ActionRoute_e route, uint8_t action_id);
uint8_t action_queue_start(struct Class1 *me);
uint8_t action_queue_start_single(ActionRoute_e route, uint8_t action_id);
uint8_t action_queue_start_combo(ActionCmd_t first, ActionCmd_t second);
const JumpProfile_t *action_get_jump_profile(const struct Class1 *me);
const ClimbProfile_t *action_get_climb_profile(const struct Class1 *me);
uint16_t action_get_wait_ticks(const struct Class1 *me);

#endif


