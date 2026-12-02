#include "data_process.h"


/**
 * \brief 平滑滤波器初始化
 * \param[in] alpha 滤波系数
 */
void smooth_filter_initialize(smooth_filter_t* filter, float Gain_Q, float Gain_R)
{
    filter->g_kal_Q = Gain_Q;     
	  filter->g_kal_R = Gain_R;
	  filter->p_now = 0.2f;
}
/**
 * \brief 平滑滤波器更新 
 * \param[in] smooth_filter struct
 * \param[in] 新测量值
 * \return filtered val
 */
float smooth_filter_update(smooth_filter_t* filter, float inputData)
{
	  if(filter->cnt <= KF_STABLE_CYCLE_NUM){
    filter->p_mid = filter->p_now + filter->g_kal_Q;             //p_mid=p(k|k-1),p_last=p(k-1|k-1),Q=噪声
    filter->kg = filter->p_mid / (filter->p_mid + filter->g_kal_R);
    filter->x_last = filter->x_last + filter->kg * (inputData - filter->x_last); //估计出的最优值
    filter->p_now = (1 - filter->kg) * filter->p_mid;                       //最优值对应的协方差
		filter->cnt ++;
		}
		else{
		filter->x_last = filter->x_last + filter->kg * (inputData - filter->x_last);
		}
		return filter->x_last;
}

/**
 * \brief 角度限制
 * \param[in] angle 输入角度
 * \param[in] limitMIN 角度上限
 * \param[in] limitMAX 角度下限
 * \return 限幅后的角度值 
 */
float angle_limit(float angle, float limitMIN, float limitMAX)
{
	if (isnan(angle)) {
		return angle;
	}
	float stride = limitMAX - limitMIN;
	while  (angle < limitMIN)
		angle += stride;
	while (angle > limitMAX)
		angle -= stride;
	return angle;
}

