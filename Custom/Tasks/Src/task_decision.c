/*
 * @file  task_decision.c
 * @brief 决策任务的"薄入口"：等通知、喂状态机、串联决策链。
 *
 * 这个任务不是固定周期跑的，而是被 task_receive"叫醒"——来一帧遥控/裁判数据跑一次。
 * 所以它的实际节奏跟遥控帧率走（约 14 ms 一帧），这也是下面那个 fallback=0.014f 的来历。
 *
 * 串行顺序（改之前先想清楚各步的依赖）：
 *   ① state_machine_update       拨杆/按键 → 状态机事件（含哨兵比赛阶段门控）
 *   ② UnifiedMode_ProcessNavigationState  导航速度/动作 → 目标
 *   ③ Class1_handler             遥控/键鼠 → 速度、转向、腿长等目标
 *   ④ UnifiedMode_DecisionIoUpdate 汇总 → 板间 CAN 发送
 */
#include "task_decision_internal.h"
#include "bsp_dwt.h"
#include "robot_profile.h"

void task_decision(void *parameters)
{
    (void)parameters;

    /* 一次性初始化：决策侧运行时状态、统一模式（步兵/哨兵）、QP 状态机实例 */
    decision_runtime_initialize();
    UnifiedMode_Init();
    state_machine_initialize(&StateMachine);

    while (1) {
        /* 调试器改机型 ID 会被这里消费（Watch 里写 robotProfileDebugRequestId 即可） */
        RobotProfile_DebugPoll();
        /* 等 50 tick（50 ms）还没等到新数据，就认为遥控丢了：
           给状态机投一个 RC_LOST_SIG（状态机会置 RC_LOST 并蜂鸣提示），
           然后进入"没有遥控"的降级循环，只跑板间通信，保证车不乱动但不失联。 */
        if (ulTaskNotifyTake(pdTRUE, 50) == 0) {
            QEvt *pevt = Q_NEW(QEvt, RC_LOST_SIG);
            QACTIVE_POST(AO_Class1, pevt, NULL);
            while (ulTaskNotifyTake(pdTRUE, 50) == 0) {
                RobotProfile_DebugPoll();
                UnifiedMode_DecisionIoUpdate();
            }
        }
        /* 记录这一拍的实际间隔；0.014f 是"正常遥控帧间隔"的估计值，只用于统计偏差 */
        (void)runtime_task_period_sample(&RuntimeMonitor.decision_task,
                                         &RuntimeMonitor.decision_task_probe,
                                         0.014f);

        /* 给 QP 状态机推一拍时间事件：状态机内部超时/沿时靠它推进 */
        QTIMEEVT_TICK_X(0, 0);
#ifdef MONITOR
        TaskMonitor.frame.decision++;
#endif
        /* ① 输入 → 状态机事件 */
        state_machine_update(&StateMachine, &rcCmdData, &rcCmdData_last);
        RobotProfile_DebugPoll();
        /* ② 导航（NUC）状态处理，只有右拨杆下档 / 比赛进行中才真正生效 */
        UnifiedMode_ProcessNavigationState(&StateMachine, &rcCmdData, &rcCmdData_last, StateMachine.SW_R);
        /* ③ 人（遥控器/键鼠）的意图 → 速度、转向、腿长、动作目标 */
        Class1_handler(&rcCmdData, &StateMachine);
        /* ④ 收口：把当前状态打包发给云台板（0x100/0x314/0x315/0x316） */
        UnifiedMode_DecisionIoUpdate();
    }
}
