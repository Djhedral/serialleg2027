/*
 * @file  task_decision.h
 * @brief 决策层对外接口：任务入口、状态机、板间通信、导航/统一模式桥接。
 *
 * 为什么这个头文件暴露这么多函数：
 *   状态机是 QM 生成的（qm_FSM/directory1/decision.c），它需要回调这些手写函数；
 *   同时导航任务、USB 接收、裁判通信也需要从这里取状态。所以它是"决策层与外界"的
 *   唯一窗口，但内部实现细节（task_decision_input/state/support）不应该被外部 include。
 */
#ifndef _TASK_DECISION_H_
#define _TASK_DECISION_H_

#include "task_general.h"
#include "controller.h"
#include "remote_control.h"

/* 导航（NUC）下发的底盘动作编号，和导航帧里的 cmd 字段一一对应：
   NORMAL 普通行驶、SINGLE_STAGE 上单级台阶、FLY_SLOPE 飞坡、DOUBLE_STAGE 上两级台阶、
   MINI_STAGE 小台阶（chassis_mode 侧的编号，注意它和上面四个不是同一个枚举空间） */
#define NAVIGATION_CHASSISCMD_NORMAL 0U
#define NAVIGATION_CHASSISCMD_SINGLE_STAGE 1U
#define NAVIGATION_CHASSISCMD_FLY_SLOPE 2U
#define NAVIGATION_CHASSISCMD_DOUBLE_STAGE 3U
#define NAVIGATION_CHASSISMODE_MINI_STAGE 4U

/* 决策任务入口：由 qpc-init.c 创建，优先级 5、栈 256，靠 task_receive 通知驱动 */
void task_decision(void *parameters);
/* QP 状态机的定时心跳：把 QTimeEvt 的 tick 转成状态机信号 */
void state_machine_initialize(StateRegisterTypedef *const state);
/* 每拍把"遥控器拨杆/按键"翻译成状态机事件（含哨兵比赛阶段门控） */
void state_machine_update(StateRegisterTypedef *const state, rc_command_data_t *const cmd, rc_command_data_t *const cmd_last);
/* 通过 hfdcan3 把底盘信息打包发给云台板（0x100/0x314/0x315/0x316） */
void BoardComm_InfoUpdate(void);
/* 遥控丢帧时的处理：蜂鸣提示 + 标记 RC_LOST */
void RC_Lost_handler(void);
/* 云台跟随：把云台 yaw 折算成底盘转向目标；adjust 版本做平滑过渡 */
void follow_adjust(uint8_t id1, uint8_t id2);
void follow_descision(uint8_t id1, uint8_t id2);
/* 从小陀螺退出时先保持一下前向，避免瞬间甩头 */
void StartRotateExitFrontFollowHold(void);
/* 判断当前该用普通遥控还是 PC/导航控制，并把结果写进状态机 */
void NormalOrPC(void);
/* 切换腿长档位 / 读当前腿长(m) */
void SetLegLength(leglength_enum_t desire);
float GetLegLength(void);
/* 上台阶动作的起止钩子（up_adjust_end 目前是空实现，保留接口） */
void up_adjust_start(void);
void up_adjust_end(void);
/* 统一模式（步兵/哨兵共用一套决策，运行时切换） */
void UnifiedMode_Init(void);
void UnifiedMode_CreateBackgroundTasks(void);
void UnifiedMode_UsbReceiveHandler(uint8_t *buffer, uint32_t size);
void UnifiedMode_DecisionIoUpdate(void);
void UnifiedMode_ProcessNavigationState(StateRegisterTypedef *const Sm,
                                        rc_command_data_t *const cmd,
                                        rc_command_data_t *const cmd_last,
                                        uint8_t effective_switchr);
void UnifiedMode_Toggle(void);
uint8_t UnifiedMode_IsSentry(void);
uint8_t UnifiedMode_GetCurrentMode(void);
/* 导航帧解出来的底盘动作 / 速度目标，供决策层读取 */
uint8_t UnifiedMode_GetNavigationChassisCmd(void);
float UnifiedMode_GetNavigationTargetSpeedX(void);
float UnifiedMode_GetNavigationTargetSpeedW(void);
/* 裁判交互发送任务（20 ms 一次），由 qpc-init.c 创建 */
void RefereeCommTask(void *pvParameters);

#endif
