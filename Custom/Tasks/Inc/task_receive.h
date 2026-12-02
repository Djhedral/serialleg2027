/*
 * @file  task_receive.h
 * @brief 接收任务对外声明（当前只有 include 汇聚，没有对外函数）。
 *
 * 接收任务的全部入口（task_receive、UART 回调）都定义在 task_receive.c 里，
 * 由 CubeMX 的中断向量直接调用，所以这里不需要再声明。
 * 保留这个头文件是为了让任务层的文件统一 include 一套依赖。
 */
#ifndef __TASK_RECEIVE_H_
#define __TASK_RECEIVE_H_

#include "task_general.h"
#include "remote_control.h"
#include "distance_measure.h"
#endif
// ---------------------- End of File ---------------------- //