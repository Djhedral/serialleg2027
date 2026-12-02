#ifndef _CONFIG_H_
#define _CONFIG_H_

//-------------------------------------------------------------------
//  系统配置区域
//-------------------------------------------------------------------

#define OUTPUT  1 //是否使能底盘输出
#define HIP_ON  1//是否使能髋电机输出0
#define WHEEL_ON 1//是否使能轮输出
#define HEADLESS_MODE 0//如果拆了头就打开
#define INFANTRY_MODE 0U
#define SENTRY_MODE 1U
#define POWER_CONTROL_ENABLE 0
#define SAFE_CAP_OFFLINE_BUZZER_ENABLE 0U
#define SAFE_MOTOR_OFFLINE_BUZZER_ENABLE 0U

// 1: use EKF Euler branch-fix logic, 0: keep original Euler solution
#define EKF_FIX_ENABLE 1
#define EKF_BIAS_JACOBIAN_APPROX 0
#define EKF_BIAS_JACOBIAN_EXACT 1
#define EKF_BIAS_JACOBIAN_MODE EKF_BIAS_JACOBIAN_APPROX
#define LQR_NUM_STATE 10
#define LQR_NUM_STATE_I 10
#define LQR_NUM_OUTPUT 4
#define VMC_NUM_WORKSPACE 2
#define VMC_NUM_JOINTSPACE 2


#define WHEEL_RADIUS 0.060f         //驱动轮半径(m)
#define LEGLENGTH_MAX 0.33f
#define LEGLENGTH_MIN 0.15f
#define POLY_DEGREE 6
#define IMU_SAMPLE_PERIOD_S 0.001f
#define ESTIMATE_TASK_NOTIFY_DECIMATION 1U
#define CONTROL_TASK_NOTIFY_DECIMATION 1U
#define ESTIMATE_TASK_PERIOD_S (IMU_SAMPLE_PERIOD_S * (float)(ESTIMATE_TASK_NOTIFY_DECIMATION))
#define CONTROL_TASK_PERIOD_S (ESTIMATE_TASK_PERIOD_S * (float)(CONTROL_TASK_NOTIFY_DECIMATION))
#define CONTROL_DEBUG_TX_DECIMATION 20U
#define Controltask_delay CONTROL_TASK_PERIOD_S
#define BODY_WEIGHT_INFANTRY 100.0f
#define BODY_WEIGHT_SENTRY 230.0f
float RobotProfile_GetBodyWeight(void);
#define BODY_WEIGHT (RobotProfile_GetBodyWeight())
#define SPRING_K  1100.f // 1000
#define KF_STABLE_CYCLE_NUM 3000
#define SPEEDWS 550
#define DOUBLE_STAGE_AUTO_VEL 0.80f
#define JUMP
#define SPEEDCOFF (245.f)
#define SPEEDCOFFAD (400.f)
#define GETSPEEDINT16(x) ((int16_t)(x*SPEEDCOFF))

// BMI088 accelerometer six-face calibration in m/s^2.
// calibrated = (measured - offset) * scale
#define BMI088_ACCEL_CALI_ENABLE 1
#define BMI088_ACCEL_CALI_GRAVITY 9.80665f
#define BMI088_ACCEL_CALI_OFFSET_X 0.029459f
#define BMI088_ACCEL_CALI_OFFSET_Y -0.025325f
#define BMI088_ACCEL_CALI_OFFSET_Z 0.043416f
#define BMI088_ACCEL_CALI_SCALE_X 1.005061f
#define BMI088_ACCEL_CALI_SCALE_Y 1.005603f
#define BMI088_ACCEL_CALI_SCALE_Z 1.003487f

#ifdef MONITOR
#include <stdint.h>
/**
 * \brief 任务运行监测结构体 
 */
typedef struct 
{
    struct
    {
        uint8_t control;
        uint8_t decision;
        uint8_t estimate;
        uint8_t receive;
    } frame;
    
} task_monitor_t;
#endif

#endif
// ---------------------- End of File ---------------------- //
