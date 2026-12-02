#ifndef _DATA_PROCESS_H_
#define _DATA_PROCESS_H_

#include <stdlib.h>
#include "math.h"
#include "controller.h"
#include "def_state.h"

#define Limiter(val,max) ((val)<(-max)?(-max):((val)>(max)?(max):(val)))
#define Limiter_HOL(val,max,low) ((val)<(low)?(low):((val)>(max)?(max):(val)))


/**
 * \brief 平滑滤波器结构体 
 */
typedef struct
{
	  float x_last;                                     
	  float g_kal_Q;
    float g_kal_R;
    float kg;      //增益K
    float p_mid;   //P中间值（预测值）        
    float p_now;   //迭代时最优值对应的协方差
	  int16_t cnt;
} smooth_filter_t;

typedef struct
{
	uint32_t is_valid;
	float pitch,roll,yaw;
	uint32_t timestamp;
}ChassisPose;
/**
 * \brief 平滑滤波器初始化
 * \param[in] alpha 滤波系数
 */
void smooth_filter_initialize(smooth_filter_t* filter, float Q ,float R);

/**
 * \brief 平滑滤波器更新 
 */
float smooth_filter_update(smooth_filter_t* filter, float inputData);

/**
 * \brief 角度限制
 * \param[in] angle 输入角度
 * \param[in] limitMIN 角度上限
 * \param[in] limitMAX 角度下限
 * \return 限幅后的角度值 
 */
float angle_limit(float angle, float limitMIN, float limitMAX);

void kalman_Filter(float *inputData);
#endif
