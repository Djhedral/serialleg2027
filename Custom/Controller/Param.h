/*
 ******************************************************************************
 * @file    Param.h
 * @brief   LQR 增益表的对外声明（实现在 Param.c，由 MATLAB 生成）。
 *
 * 这四组数组的区别，一句话：
 *   K_data        某一组腿长下算好的增益表（一维，按行优先展开，4×10 = 40 个数）
 *   Poly_data     真正的运行时数据：[4][10][7]，每个元素一条关于腿长的 6 次多项式
 *   A_Poly/B_Poly 整车模型 A/B 矩阵的多项式形式，当前没有读者，仅调试参考
 *   A_data/B_data 插值后的 A/B 结果，当前恒为 0（程序里 memset 清零后没人填）
 * 注意：系数顺序是"从高次到低次"，和 Poly_Cal 的实现对应。
 ******************************************************************************
 */
#ifndef _PARAM_H_
#define _PARAM_H_
#include "config.h"

extern float K_data[LQR_NUM_OUTPUT * LQR_NUM_STATE_I] ;
extern float Poly_data[LQR_NUM_OUTPUT][LQR_NUM_STATE_I][POLY_DEGREE + 1];
extern float A_data[LQR_NUM_STATE];
extern float B_data[LQR_NUM_OUTPUT];
extern float A_Poly_Data[1][LQR_NUM_STATE][POLY_DEGREE+1];
extern float B_Poly_Data[1][LQR_NUM_OUTPUT][POLY_DEGREE+1];

void Param_ApplyRobotProfile(void);
#endif
