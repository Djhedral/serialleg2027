/*
 * @file  task_control.h
 * @brief 控制任务的对外声明。
 *
 * 这一层只暴露一个入口：控制任务线程函数。真正的控制计算在 task_control_core.c，
 * 输出与保护在 task_control_output.c，外部模块不需要直接碰它们。
 */
#ifndef __TASK_CONTROL_H_
#define __TASK_CONTROL_H_

#include "task_general.h"

/* 控制任务入口：由 src/qpc_init/qpc-init.c 在 QF_onStartup() 里创建，
   优先级 5、栈 1024 words、周期 1 ms，循环顺序见 task_control.c */
void task_control(void *parameters);

#endif
