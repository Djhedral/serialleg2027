/*
 * @file  task_control.c
 * @brief 控制任务的"薄入口"：只负责初始化和 1 ms 定时循环，不放业务细节。
 *
 * 分工（改代码时按这个找地方，别往本文件里塞逻辑）：
 *   task_control.c        调度顺序、周期
 *   task_control_core.c   算什么（状态组装、LQR、腿长/腿力、髋力矩）
 *   task_control_output.c 怎么发（限幅、功率限制、CAN 下发、失能）
 *
 * 本文件唯一的"规矩"是循环里那 6 行的顺序，尤其
 * system_estimate → system_update 必须挨着，且都排在 system_output 之前：
 * 先量、再算、最后发。顺序一变就会用到上一拍的旧数据，表现是"车莫名其妙地慢半拍"。
 */
#include "task_control_internal.h"

void task_control(void *parameters)
{
    extern void DivergenceDetect(void);
    TickType_t last_wake_time;

    (void)parameters;

    /* 上电一次性初始化：控制器参数表、多项式自检、电机对象 */
    controller_initialize();
    PolyDataVerify();
    motor_initialize();

    /* 先等 500 ms 再进循环：给 IMU / CAN / 遥控留出收几帧数据的时间，
       否则第一拍会用全 0 的状态去算，输出会很离谱 */
    vTaskDelay(pdMS_TO_TICKS(500U));
    last_wake_time = xTaskGetTickCount();
    TaskCon = Controltask_delay;

    while (1) {
        /* vTaskDelayUntil 按固定节拍唤醒：循环体偶尔变长也不会累积漂移（这是它和 vTaskDelay 的关键区别） */
        (void)vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS((uint32_t)(Controltask_delay * 1000.0f)));
        /* 实测这一拍真实花了多久，写进 RuntimeMonitor，调试时用来看周期抖动 */
        TaskCon = runtime_task_period_sample(&RuntimeMonitor.control_task,
                                             &RuntimeMonitor.control_task_probe,
                                             Controltask_delay);
#ifdef MONITOR
        TaskMonitor.frame.control++;
#endif
        /* ---- 下面 6 行的顺序不要改 ---- */
        system_estimate();        /* 把传感器数据整理成 10 个状态量 */
        system_update();          /* LQR + 腿长/腿力/髋力矩，算出这一拍的输出 */
        DivergenceDetect();       /* 数值发散检测（NaN / 爆大值），出事就进保护 */
        control_update_led();     /* 底盘灯效与状态指示 */
        system_output();          /* 功率限制 + 限幅 + 真正写 CAN */
        control_debug_transmit(); /* 通过 USART10 发调试帧给上位机 */
    }
}
