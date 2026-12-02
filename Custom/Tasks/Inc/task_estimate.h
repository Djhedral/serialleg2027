/*
 * @file  task_estimate.h
 * @brief 状态估计任务对外声明。
 *
 * 这个任务的产物是全局的 estimateData（姿态、轮速、腿角、里程计），
 * 控制层、决策层、功率限制都读它，但只允许 task_estimate.c 写。
 */
#ifndef __TASK_ESTIMATE_H_
#define __TASK_ESTIMATE_H_

#include "task_general.h"

/* 估计任务入口：优先级 5、栈 512，1 ms 周期（由 IMU 采样节奏驱动） */
void task_estimate(void *parameter);
/* IMU 数据到位后调用：跑四元数 EKF、更新姿态。由 INS_task 直接调用，
   所以这个函数运行在 INS_task 上下文（优先级 7），不要在里面做耗时操作 */
void imu_update(void);

#endif
