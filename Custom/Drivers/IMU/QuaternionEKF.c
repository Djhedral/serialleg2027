//使用前应检查内存申请，防止空间申请失败导致矩阵错误！！！
#include "QuaternionEKF.h"

#include "QuaternionEKF.h"
#include "config.h"

#ifndef EKF_FIX_ENABLE
#define EKF_FIX_ENABLE 1
#endif

#ifndef EKF_BIAS_JACOBIAN_APPROX
#define EKF_BIAS_JACOBIAN_APPROX 0
#endif

#ifndef EKF_BIAS_JACOBIAN_EXACT
#define EKF_BIAS_JACOBIAN_EXACT 1
#endif

#ifndef EKF_BIAS_JACOBIAN_MODE
#define EKF_BIAS_JACOBIAN_MODE EKF_BIAS_JACOBIAN_EXACT
#endif

QEKF_INS_t QEKF_INS;

//extern float debug_f[36],debug_p[36],debug_k[18],debug_q[36],debug_h[18],debug_temp[36],debug_temp1[36],debug_vector[3],debug_vector1[3],debug_pminus[36];
//void debug(KalmanFilter_t* kf){

//     memcpy(debug_q,kf->Q.pData,sizeof(float)*36);
//		 memcpy(debug_pminus,kf->P.pData,sizeof(float)*36);
//		 memcpy(debug_p,kf->P.pData,sizeof(float)*36);
//		 memcpy(debug_f,kf->F.pData,sizeof(float)*36);
//		 memcpy(debug_k,kf->K.pData,sizeof(float)*18);
//	   memcpy(debug_h,kf->H.pData,sizeof(float)*18);
//	   memcpy(debug_temp,kf->temp_matrix.pData,sizeof(float)*kf->temp_matrix.numCols*kf->temp_matrix.numRows);
//	   memcpy(debug_temp1,kf->temp_matrix1.pData,sizeof(float)*kf->temp_matrix1.numCols*kf->temp_matrix1.numRows);
//	   memcpy(debug_vector,kf->temp_vector.pData,sizeof(float)*3);
//	   memcpy(debug_vector1,kf->temp_vector1.pData,sizeof(float)*3);
//}
const float IMU_QuaternionEKF_F[36] = {1, 0, 0, 0, 0, 0,
                                       0, 1, 0, 0, 0, 0,
                                       0, 0, 1, 0, 0, 0,
                                       0, 0, 0, 1, 0, 0,
                                       0, 0, 0, 0, 1, 0,
                                       0, 0, 0, 0, 0, 1};
float IMU_QuaternionEKF_P[36] = {100000, 0.1, 0.1, 0.1, 0.1, 0.1,
                                 0.1, 100000, 0.1, 0.1, 0.1, 0.1,
                                 0.1, 0.1, 100000, 0.1, 0.1, 0.1,
                                 0.1, 0.1, 0.1, 100000, 0.1, 0.1,
                                 0.1, 0.1, 0.1, 0.1, 100, 0.1,
                                 0.1, 0.1, 0.1, 0.1, 0.1, 100};
float IMU_QuaternionEKF_K[18];
float IMU_QuaternionEKF_H[18];

static float invSqrt(float x);
static float wrap_deg_180(float angle_deg);
static float angle_diff_deg(float target_deg, float reference_deg);
static float clamp_unit(float value);
static void IMU_QuaternionEKF_GetAppliedBias(const float *q, float bias_state_x, float bias_state_y, float bias_body[3]);
static void IMU_QuaternionEKF_GetBiasPartials(float q0, float q1, float q2, float q3, float bx, float by,
                                              float db_dq[3][4], float db_dbx[3], float db_dby[3]);
static void IMU_QuaternionEKF_SetBiasJacobianColumn(float *F_data, uint8_t col, float dt, float q0, float q1, float q2, float q3, const float bias_dir_body[3]);
static void IMU_QuaternionEKF_SetFExact(float *F_data, float dt, float q0, float q1, float q2, float q3,
                                        float bias_state_x, float bias_state_y, const float gyro_raw[3]);
static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf);
static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf);

static float wrap_deg_180(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg <= -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float angle_diff_deg(float target_deg, float reference_deg)
{
    return wrap_deg_180(target_deg - reference_deg);
}

static float clamp_unit(float value)
{
    if (value > 1.0f)
    {
        return 1.0f;
    }
    if (value < -1.0f)
    {
        return -1.0f;
    }
    return value;
}

static void IMU_QuaternionEKF_GetAppliedBias(const float *q, float bias_state_x, float bias_state_y, float bias_body[3])
{
    float bias_earth[3] = {bias_state_x, bias_state_y, 0.0f};
    EarthFrameToBodyFrame(bias_earth, bias_body, (float *)q);
}

static void IMU_QuaternionEKF_GetBiasPartials(float q0, float q1, float q2, float q3, float bx, float by,
                                              float db_dq[3][4], float db_dbx[3], float db_dby[3])
{
    db_dq[0][0] = 2.0f * q3 * by;
    db_dq[0][1] = 2.0f * q2 * by;
    db_dq[0][2] = -4.0f * q2 * bx + 2.0f * q1 * by;
    db_dq[0][3] = -4.0f * q3 * bx + 2.0f * q0 * by;

    db_dq[1][0] = -2.0f * q3 * bx;
    db_dq[1][1] = 2.0f * q2 * bx - 4.0f * q1 * by;
    db_dq[1][2] = 2.0f * q1 * bx;
    db_dq[1][3] = -2.0f * q0 * bx - 4.0f * q3 * by;

    db_dq[2][0] = 2.0f * q2 * bx - 2.0f * q1 * by;
    db_dq[2][1] = 2.0f * q3 * bx - 2.0f * q0 * by;
    db_dq[2][2] = 2.0f * q0 * bx + 2.0f * q3 * by;
    db_dq[2][3] = 2.0f * q1 * bx + 2.0f * q2 * by;

    db_dbx[0] = 1.0f - 2.0f * q2 * q2 - 2.0f * q3 * q3;
    db_dbx[1] = 2.0f * (q1 * q2 - q0 * q3);
    db_dbx[2] = 2.0f * (q1 * q3 + q0 * q2);

    db_dby[0] = 2.0f * (q1 * q2 + q0 * q3);
    db_dby[1] = 1.0f - 2.0f * q1 * q1 - 2.0f * q3 * q3;
    db_dby[2] = 2.0f * (q2 * q3 - q0 * q1);
}

static void IMU_QuaternionEKF_SetBiasJacobianColumn(float *F_data, uint8_t col, float dt, float q0, float q1, float q2, float q3, const float bias_dir_body[3])
{
    const float half_dt = 0.5f * dt;
    const float vx = bias_dir_body[0];
    const float vy = bias_dir_body[1];
    const float vz = bias_dir_body[2];

    F_data[col] = (q1 * vx + q2 * vy + q3 * vz) * half_dt;
    F_data[6 + col] = (-q0 * vx + q3 * vy - q2 * vz) * half_dt;
    F_data[12 + col] = (-q3 * vx - q0 * vy + q1 * vz) * half_dt;
    F_data[18 + col] = (q2 * vx - q1 * vy - q0 * vz) * half_dt;
}

static void IMU_QuaternionEKF_SetFExact(float *F_data, float dt, float q0, float q1, float q2, float q3,
                                        float bias_state_x, float bias_state_y, const float gyro_raw[3])
{
    // Exact Jacobian of x = [q0 q1 q2 q3 bx by]' derived in docs/imu/imu_bias_frame_derivation.m.
    float q[4] = {q0, q1, q2, q3};
    float db_dq[3][4];
    float db_dbx[3];
    float db_dby[3];
    float applied_bias[3];
    float omega_basis[3][4];
    float omega_x;
    float omega_y;
    float omega_z;
    const float half_dt = 0.5f * dt;

    IMU_QuaternionEKF_GetBiasPartials(q0, q1, q2, q3, bias_state_x, bias_state_y, db_dq, db_dbx, db_dby);
    IMU_QuaternionEKF_GetAppliedBias(q, bias_state_x, bias_state_y, applied_bias);

    omega_x = gyro_raw[0] - applied_bias[0];
    omega_y = gyro_raw[1] - applied_bias[1];
    omega_z = gyro_raw[2] - applied_bias[2];

    F_data[0] = 1.0f;
    F_data[1] = -omega_x * half_dt;
    F_data[2] = -omega_y * half_dt;
    F_data[3] = -omega_z * half_dt;

    F_data[6] = omega_x * half_dt;
    F_data[7] = 1.0f;
    F_data[8] = omega_z * half_dt;
    F_data[9] = -omega_y * half_dt;

    F_data[12] = omega_y * half_dt;
    F_data[13] = -omega_z * half_dt;
    F_data[14] = 1.0f;
    F_data[15] = omega_x * half_dt;

    F_data[18] = omega_z * half_dt;
    F_data[19] = omega_y * half_dt;
    F_data[20] = -omega_x * half_dt;
    F_data[21] = 1.0f;

    omega_basis[0][0] = -q1;
    omega_basis[0][1] = q0;
    omega_basis[0][2] = q3;
    omega_basis[0][3] = -q2;

    omega_basis[1][0] = -q2;
    omega_basis[1][1] = -q3;
    omega_basis[1][2] = q0;
    omega_basis[1][3] = q1;

    omega_basis[2][0] = -q3;
    omega_basis[2][1] = q2;
    omega_basis[2][2] = -q1;
    omega_basis[2][3] = q0;

    IMU_QuaternionEKF_SetBiasJacobianColumn(F_data, 4, dt, q0, q1, q2, q3, db_dbx);
    IMU_QuaternionEKF_SetBiasJacobianColumn(F_data, 5, dt, q0, q1, q2, q3, db_dby);

    for (uint8_t col = 0; col < 4; col++)
    {
        const float domega_x = -db_dq[0][col];
        const float domega_y = -db_dq[1][col];
        const float domega_z = -db_dq[2][col];

        for (uint8_t row = 0; row < 4; row++)
        {
            F_data[row * 6 + col] += half_dt * (omega_basis[0][row] * domega_x +
                                                 omega_basis[1][row] * domega_y +
                                                 omega_basis[2][row] * domega_z);
        }
    }
}


/**
 * @brief Quaternion EKF initialization and some reference value
 * @param[in] process_noise1 quaternion process noise    10
 * @param[in] process_noise2 gyro bias process noise     0.001
 * @param[in] measure_noise  accel measure noise         1000000
 * @param[in] lambda         fading coefficient          0.9996
 * @param[in] lpf            lowpass filter coefficient  0
 */
													
																 
void IMU_QuaternionEKF_Init(float process_noise1, float process_noise2, float measure_noise, float lambda, float lpf)
{
    QEKF_INS.Initialized = 1;
    QEKF_INS.Q1 = process_noise1;
    QEKF_INS.Q2 = process_noise2;
    QEKF_INS.R = measure_noise;
    QEKF_INS.ChiSquareTestThreshold = 1e-8;
    QEKF_INS.ConvergeFlag = 0;
    QEKF_INS.ErrorCount = 0;
    QEKF_INS.UpdateCount = 0;
    if (lambda > 1)
    {
        lambda = 1;
    }
    QEKF_INS.lambda = lambda;
    QEKF_INS.accLPFcoef = lpf;

    // 初始化矩阵维度信息
    Kalman_Filter_Init(&QEKF_INS.IMU_QuaternionEKF, 6, 0, 3);
    Matrix_Init(&QEKF_INS.ChiSquare, 1, 1, (float *)QEKF_INS.ChiSquare_Data);

    // 姿态初始化
    QEKF_INS.IMU_QuaternionEKF.xhat_data[0] = 1;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[1] = 0;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[2] = 0;
    QEKF_INS.IMU_QuaternionEKF.xhat_data[3] = 0;

    // 自定义函数初始化,用于扩展或增加kf的基础功能
    QEKF_INS.IMU_QuaternionEKF.User_Func0_f = IMU_QuaternionEKF_Observe;
    QEKF_INS.IMU_QuaternionEKF.User_Func1_f = IMU_QuaternionEKF_F_Linearization_P_Fading;
    QEKF_INS.IMU_QuaternionEKF.User_Func2_f = IMU_QuaternionEKF_SetH;
    QEKF_INS.IMU_QuaternionEKF.User_Func3_f = IMU_QuaternionEKF_xhatUpdate;

    // 设定标志位,用自定函数替换kf标准步骤中的SetK(计算增益)以及xhatupdate(后验估计/融合)
    QEKF_INS.IMU_QuaternionEKF.SkipEq3 = TRUE;
    QEKF_INS.IMU_QuaternionEKF.SkipEq4 = TRUE;

    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));
    memcpy(QEKF_INS.IMU_QuaternionEKF.P_data, IMU_QuaternionEKF_P, sizeof(IMU_QuaternionEKF_P));
}

/**
 * @brief Quaternion EKF update
 * @param[in]       gyro x y z in rad/s
 * @param[in]       accel x y z in m/s²
 * @param[in]       update period in s
 */

void IMU_QuaternionEKF_Update(float gx, float gy, float gz, float ax, float ay, float az, float dt)
{
    // 0.5(Ohm-Ohm^bias)*deltaT,用于更新工作点处的状态转移F矩阵
    static float halfgxdt, halfgydt, halfgzdt;
    static float accelInvNorm;
    if (!QEKF_INS.Initialized)
    {
        IMU_QuaternionEKF_Init(10, 0.001, 1000000 * 10, 0.9996 , 0);
    }

    /*   F, number with * represent vals to be set
     0      1*     2*     3*     4     5
     6*     7      8*     9*    10    11
    12*    13*    14     15*    16    17
    18*    19*    20*    21     22    23
    24     25     26     27     28    29
    30     31     32     33     34    35
    */
    QEKF_INS.dt = dt;
    QEKF_INS.GyroRaw[0] = gx;
    QEKF_INS.GyroRaw[1] = gy;
    QEKF_INS.GyroRaw[2] = gz;

    IMU_QuaternionEKF_GetAppliedBias(QEKF_INS.IMU_QuaternionEKF.xhat_data,
                                     QEKF_INS.IMU_QuaternionEKF.xhat_data[4],
                                     QEKF_INS.IMU_QuaternionEKF.xhat_data[5],
                                     QEKF_INS.GyroBias);
    QEKF_INS.Gyro[0] = gx - QEKF_INS.GyroBias[0];
    QEKF_INS.Gyro[1] = gy - QEKF_INS.GyroBias[1];
    QEKF_INS.Gyro[2] = gz - QEKF_INS.GyroBias[2];
  
    // set F
    halfgxdt = 0.5f * QEKF_INS.Gyro[0] * dt;
    halfgydt = 0.5f * QEKF_INS.Gyro[1] * dt;
    halfgzdt = 0.5f * QEKF_INS.Gyro[2] * dt;

    // 此部分设定状态转移矩阵F的左上角部分 4x4子矩阵,即0.5(Ohm-Ohm^bias)*deltaT,右下角有一个2x2单位阵已经初始化好了
    // 注意在predict步F的右上角是4x2的零矩阵,因此每次predict的时候都会调用memcpy用单位阵覆盖前一轮线性化后的矩阵
    memcpy(QEKF_INS.IMU_QuaternionEKF.F_data, IMU_QuaternionEKF_F, sizeof(IMU_QuaternionEKF_F));

    QEKF_INS.IMU_QuaternionEKF.F_data[1] = -halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[2] = -halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[3] = -halfgzdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[6] = halfgxdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[8] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[9] = -halfgydt;

    QEKF_INS.IMU_QuaternionEKF.F_data[12] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[13] = -halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[15] = halfgxdt;

    QEKF_INS.IMU_QuaternionEKF.F_data[18] = halfgzdt;
    QEKF_INS.IMU_QuaternionEKF.F_data[19] = halfgydt;
    QEKF_INS.IMU_QuaternionEKF.F_data[20] = -halfgxdt;

    // accel low pass filter,加速度过一下低通滤波平滑数据,降低撞击和异常的影响
    if (QEKF_INS.UpdateCount == 0) // 如果是第一次进入,需要初始化低通滤波
    {
        QEKF_INS.Accel[0] = ax;
        QEKF_INS.Accel[1] = ay;
        QEKF_INS.Accel[2] = az;
    }
    QEKF_INS.Accel[0] = QEKF_INS.Accel[0] * QEKF_INS.accLPFcoef / (QEKF_INS.dt + QEKF_INS.accLPFcoef) + ax * QEKF_INS.dt / (QEKF_INS.dt + QEKF_INS.accLPFcoef);
    QEKF_INS.Accel[1] = QEKF_INS.Accel[1] * QEKF_INS.accLPFcoef / (QEKF_INS.dt + QEKF_INS.accLPFcoef) + ay * QEKF_INS.dt / (QEKF_INS.dt + QEKF_INS.accLPFcoef);
    QEKF_INS.Accel[2] = QEKF_INS.Accel[2] * QEKF_INS.accLPFcoef / (QEKF_INS.dt + QEKF_INS.accLPFcoef) + az * QEKF_INS.dt / (QEKF_INS.dt + QEKF_INS.accLPFcoef);

    // set z,单位化重力加速度向量
    accelInvNorm = invSqrt(QEKF_INS.Accel[0] * QEKF_INS.Accel[0] + QEKF_INS.Accel[1] * QEKF_INS.Accel[1] + QEKF_INS.Accel[2] * QEKF_INS.Accel[2]);
    for (uint8_t i = 0; i < 3; i++)
    {
        QEKF_INS.IMU_QuaternionEKF.MeasuredVector[i] = QEKF_INS.Accel[i] * accelInvNorm; // 用加速度向量更新量测值
			//debug[i] = QEKF_INS.Accel[i] * accelInvNorm;
    }

    // get body state
    QEKF_INS.gyro_norm = 1.0f / invSqrt(QEKF_INS.Gyro[0] * QEKF_INS.Gyro[0] +
                                        QEKF_INS.Gyro[1] * QEKF_INS.Gyro[1] +
                                        QEKF_INS.Gyro[2] * QEKF_INS.Gyro[2]);
    QEKF_INS.accl_norm = 1.0f / accelInvNorm;

    // 如果角速度小于阈值且加速度处于设定范围内,认为运动稳定,加速度可以用于修正角速度
    // 稍后在最后的姿态更新部分会利用StableFlag来确定
    if (QEKF_INS.gyro_norm < 0.3f && QEKF_INS.accl_norm > 9.8f - 0.5f && QEKF_INS.accl_norm < 9.8f + 0.5f)
    {
        QEKF_INS.StableFlag = 1;
    }
    else
    {
        QEKF_INS.StableFlag = 0;
    }

    // set Q R,过程噪声和观测噪声矩阵
    QEKF_INS.IMU_QuaternionEKF.Q_data[0] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[7] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[14] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[21] = QEKF_INS.Q1 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[28] = QEKF_INS.Q2 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.Q_data[35] = QEKF_INS.Q2 * QEKF_INS.dt;
    QEKF_INS.IMU_QuaternionEKF.R_data[0] = QEKF_INS.R;
    QEKF_INS.IMU_QuaternionEKF.R_data[4] = QEKF_INS.R;
    QEKF_INS.IMU_QuaternionEKF.R_data[8] = QEKF_INS.R;

    // 调用kalman_filter.c封装好的函数,注意几个User_Funcx_f的调用
    Kalman_Filter_Update(&QEKF_INS.IMU_QuaternionEKF);

    // 获取融合后的数据,包括四元数和xy零飘值
    QEKF_INS.q[0] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[0];
    QEKF_INS.q[1] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[1];
    QEKF_INS.q[2] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[2];
    QEKF_INS.q[3] = QEKF_INS.IMU_QuaternionEKF.FilteredValue[3];
    QEKF_INS.GyroBias[2] = 0; // 大部分时候z轴通天,无法观测yaw的漂移

    // 利用四元数反解欧拉角
    IMU_QuaternionEKF_GetAppliedBias(QEKF_INS.q,
                                     QEKF_INS.IMU_QuaternionEKF.FilteredValue[4],
                                     QEKF_INS.IMU_QuaternionEKF.FilteredValue[5],
                                     QEKF_INS.GyroBias);
#if (EKF_FIX_ENABLE == 1)
    {
        const float rad2deg = 57.295779513f;
        const float roll_weight = 4.0f;

        const float yaw_a = atan2f(2.0f * (QEKF_INS.q[0] * QEKF_INS.q[3] + QEKF_INS.q[1] * QEKF_INS.q[2]),
                                   2.0f * (QEKF_INS.q[0] * QEKF_INS.q[0] + QEKF_INS.q[1] * QEKF_INS.q[1]) - 1.0f) * rad2deg;
        const float pitch_a = atan2f(2.0f * (QEKF_INS.q[0] * QEKF_INS.q[1] + QEKF_INS.q[2] * QEKF_INS.q[3]),
                                     2.0f * (QEKF_INS.q[0] * QEKF_INS.q[0] + QEKF_INS.q[3] * QEKF_INS.q[3]) - 1.0f) * rad2deg;
        const float roll_a = asinf(clamp_unit(-2.0f * (QEKF_INS.q[1] * QEKF_INS.q[3] - QEKF_INS.q[0] * QEKF_INS.q[2]))) * rad2deg;

        const float yaw_b = wrap_deg_180(yaw_a + 180.0f);
        const float pitch_b = wrap_deg_180(pitch_a + 180.0f);
        const float roll_b = wrap_deg_180(180.0f - roll_a);

        if (QEKF_INS.UpdateCount == 0)
        {
            QEKF_INS.Yaw = yaw_a;
            QEKF_INS.Pitch = pitch_a;
            QEKF_INS.Roll = roll_a;
        }
        else
        {
            const float dy_a = angle_diff_deg(yaw_a, QEKF_INS.Yaw);
            const float dp_a = angle_diff_deg(pitch_a, QEKF_INS.Pitch);
            const float dr_a = angle_diff_deg(roll_a, QEKF_INS.Roll);
            const float dy_b = angle_diff_deg(yaw_b, QEKF_INS.Yaw);
            const float dp_b = angle_diff_deg(pitch_b, QEKF_INS.Pitch);
            const float dr_b = angle_diff_deg(roll_b, QEKF_INS.Roll);

            const float cost_a = dy_a * dy_a + dp_a * dp_a + roll_weight * dr_a * dr_a;
            const float cost_b = dy_b * dy_b + dp_b * dp_b + roll_weight * dr_b * dr_b;

            if (cost_b < cost_a)
            {
                QEKF_INS.Yaw = yaw_b;
                QEKF_INS.Pitch = pitch_b;
                QEKF_INS.Roll = roll_b;
            }
            else
            {
                QEKF_INS.Yaw = yaw_a;
                QEKF_INS.Pitch = pitch_a;
                QEKF_INS.Roll = roll_a;
            }
        }
    }
#else
    QEKF_INS.Yaw = atan2f(2.0f * (QEKF_INS.q[0] * QEKF_INS.q[3] + QEKF_INS.q[1] * QEKF_INS.q[2]), 2.0f * (QEKF_INS.q[0] * QEKF_INS.q[0] + QEKF_INS.q[1] * QEKF_INS.q[1]) - 1.0f) * 57.295779513f;
    QEKF_INS.Pitch = atan2f(2.0f * (QEKF_INS.q[0] * QEKF_INS.q[1] + QEKF_INS.q[2] * QEKF_INS.q[3]), 2.0f * (QEKF_INS.q[0] * QEKF_INS.q[0] + QEKF_INS.q[3] * QEKF_INS.q[3]) - 1.0f) * 57.295779513f;
    QEKF_INS.Roll = asinf(-2.0f * (QEKF_INS.q[1] * QEKF_INS.q[3] - QEKF_INS.q[0] * QEKF_INS.q[2])) * 57.295779513f;
#endif

    // get Yaw total, yaw数据可能会超过360,处理一下方便其他功能使用(如小陀螺)
    if (QEKF_INS.Yaw - QEKF_INS.YawAngleLast > 180.0f)
    {
        QEKF_INS.YawRoundCount--;
    }
    else if (QEKF_INS.Yaw - QEKF_INS.YawAngleLast < -180.0f)
    {
        QEKF_INS.YawRoundCount++;
    }
    QEKF_INS.YawTotalAngle = 360.0f * QEKF_INS.YawRoundCount + QEKF_INS.Yaw;
    QEKF_INS.YawAngleLast = QEKF_INS.Yaw;
    QEKF_INS.UpdateCount++; // 初始化低通滤波用,计数测试用
}

/**
 * @brief 用于更新线性化后的状态转移矩阵F右上角的一个4x2分块矩阵,稍后用于协方差矩阵P的更新;
 *        并对零漂的方差进行限制,防止过度收敛并限幅防止发散
 *
 * @param kf
 */

static void IMU_QuaternionEKF_F_Linearization_P_Fading(KalmanFilter_t *kf)
{
    static float q0, q1, q2, q3;
    static float qInvNorm;
#if (EKF_BIAS_JACOBIAN_MODE == EKF_BIAS_JACOBIAN_APPROX)
    float bias_dir_x[3];
    float bias_dir_y[3];
#endif

    q0 = kf->xhatminus_data[0];
    q1 = kf->xhatminus_data[1];
    q2 = kf->xhatminus_data[2];
    q3 = kf->xhatminus_data[3];

    // quaternion normalize
    qInvNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    for (uint8_t i = 0; i < 4; i++)
    {
        kf->xhatminus_data[i] *= qInvNorm;
    }
    q0 = kf->xhatminus_data[0];
    q1 = kf->xhatminus_data[1];
    q2 = kf->xhatminus_data[2];
    q3 = kf->xhatminus_data[3];
    /*  F, number with * represent vals to be set
     0     1     2     3     4*     5*
     6     7     8     9    10*    11*
    12    13    14    15    16*    17*
    18    19    20    21    22*    23*
    24    25    26    27    28     29
    30    31    32    33    34     35
    */
#if (EKF_BIAS_JACOBIAN_MODE == EKF_BIAS_JACOBIAN_EXACT)
    IMU_QuaternionEKF_SetFExact(kf->F_data, QEKF_INS.dt, q0, q1, q2, q3,
                                kf->xhatminus_data[4], kf->xhatminus_data[5], QEKF_INS.GyroRaw);
#else
    IMU_QuaternionEKF_GetAppliedBias(kf->xhatminus_data, 1.0f, 0.0f, bias_dir_x);
    IMU_QuaternionEKF_GetAppliedBias(kf->xhatminus_data, 0.0f, 1.0f, bias_dir_y);
    IMU_QuaternionEKF_SetBiasJacobianColumn(kf->F_data, 4, QEKF_INS.dt, q0, q1, q2, q3, bias_dir_x);
    IMU_QuaternionEKF_SetBiasJacobianColumn(kf->F_data, 5, QEKF_INS.dt, q0, q1, q2, q3, bias_dir_y);
#endif

    // fading filter,防止零飘参数过度收敛
    kf->P_data[28] /= QEKF_INS.lambda;
    kf->P_data[35] /= QEKF_INS.lambda;

    // 限幅,防止发散
    if (kf->P_data[28] > 10000)
    {
        kf->P_data[28] = 10000;
    }
    if (kf->P_data[35] > 10000)
    {
        kf->P_data[35] = 10000;
    }
}

/**
 * @brief 在工作点处计算观测函数h(x)的Jacobi矩阵H
 *
 * @param kf
 */
static void IMU_QuaternionEKF_SetH(KalmanFilter_t *kf)
{
    static float doubleq0, doubleq1, doubleq2, doubleq3;
    /* H
     0     1     2     3     4     5
     6     7     8     9    10    11
    12    13    14    15    16    17
    last two cols are zero
    */
    // set H
    doubleq0 = 2 * kf->xhatminus_data[0];
    doubleq1 = 2 * kf->xhatminus_data[1];
    doubleq2 = 2 * kf->xhatminus_data[2];
    doubleq3 = 2 * kf->xhatminus_data[3];

    memset(kf->H_data, 0, sizeof_float * kf->zSize * kf->xhatSize);

    kf->H_data[0] = -doubleq2;
    kf->H_data[1] = doubleq3;
    kf->H_data[2] = -doubleq0;
    kf->H_data[3] = doubleq1;

    kf->H_data[6] = doubleq1;
    kf->H_data[7] = doubleq0;
    kf->H_data[8] = doubleq3;
    kf->H_data[9] = doubleq2;

    kf->H_data[12] = doubleq0;
    kf->H_data[13] = -doubleq1;
    kf->H_data[14] = -doubleq2;
    kf->H_data[15] = doubleq3;
}

/**
 * @brief 利用观测值和先验估计得到最优的后验估计
 *        加入了卡方检验以判断融合加速度的条件是否满足
 *        同时引入发散保护保证恶劣工况下的必要量测更新
 *
 * @param kf
 */

static void IMU_QuaternionEKF_xhatUpdate(KalmanFilter_t *kf)
{
    static float q0, q1, q2, q3;
     
    kf->MatStatus = Matrix_Transpose(&kf->H, &kf->HT); // z|x => x|z
    kf->temp_matrix.numRows = kf->H.numRows;
    kf->temp_matrix.numCols = kf->Pminus.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->H, &kf->Pminus, &kf->temp_matrix); // temp_matrix = H·P'(k)
	 
    kf->temp_matrix1.numRows = kf->temp_matrix.numRows;
    kf->temp_matrix1.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->HT, &kf->temp_matrix1); // temp_matrix1 = H·P'(k)·HT
	 
    kf->S.numRows = kf->R.numRows;
    kf->S.numCols = kf->R.numCols;
    kf->MatStatus = Matrix_Add(&kf->temp_matrix1, &kf->R, &kf->S); // S = H P'(k) HT + R
	 
    kf->MatStatus = Matrix_Inverse(&kf->S, &kf->temp_matrix1);     // temp_matrix1 = inv(H·P'(k)·HT + R)

    q0 = kf->xhatminus_data[0];
    q1 = kf->xhatminus_data[1];
    q2 = kf->xhatminus_data[2];
    q3 = kf->xhatminus_data[3];

    kf->temp_vector.numRows = kf->H.numRows;
    kf->temp_vector.numCols = 1;
    // 计算预测得到的重力加速度方向(通过姿态获取的)
    kf->temp_vector_data[0] = 2 * (q1 * q3 - q0 * q2);
    kf->temp_vector_data[1] = 2 * (q0 * q1 + q2 * q3);
    kf->temp_vector_data[2] = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3; // temp_vector = h(xhat'(k))
 
    // 计算预测值和各个轴的方向余弦
    for (uint8_t i = 0; i < 3; i++)
    {
        QEKF_INS.OrientationCosine[i] = acosf(fabsf(kf->temp_vector_data[i]));
    }

    // 利用加速度计数据修正
    kf->temp_vector1.numRows = kf->z.numRows;
    kf->temp_vector1.numCols = 1;
    kf->MatStatus = Matrix_Subtract(&kf->z, &kf->temp_vector, &kf->temp_vector1); // temp_vector1 = z(k) - h(xhat'(k))
     
    // chi-square test,卡方检验
    kf->temp_matrix.numRows = kf->temp_vector1.numRows;
    kf->temp_matrix.numCols = 1;
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix1, &kf->temp_vector1, &kf->temp_matrix); // temp_matrix = inv(H·P'(k)·HT + R)·(z(k) - h(xhat'(k)))
		 
    kf->temp_vector.numRows = 1;
    kf->temp_vector.numCols = kf->temp_vector1.numRows;
    kf->MatStatus = Matrix_Transpose(&kf->temp_vector1, &kf->temp_vector); // temp_vector = z(k) - h(xhat'(k))'
		 
    kf->MatStatus = Matrix_Multiply(&kf->temp_vector, &kf->temp_matrix, &QEKF_INS.ChiSquare);
		 
    // rk is small,filter converged/converging
    if (QEKF_INS.ChiSquare_Data[0] < 0.5f * QEKF_INS.ChiSquareTestThreshold)
    {
        QEKF_INS.ConvergeFlag = 1;
    }
    // rk is bigger than thre but once converged
    if (QEKF_INS.ChiSquare_Data[0] > QEKF_INS.ChiSquareTestThreshold && QEKF_INS.ConvergeFlag)
    {
        if (QEKF_INS.StableFlag)
        {
            QEKF_INS.ErrorCount++; // 载体静止时仍无法通过卡方检验
        }
        else
        {
            QEKF_INS.ErrorCount = 0;
        }

        if (QEKF_INS.ErrorCount > 50)
        {
            // 滤波器发散
            QEKF_INS.ConvergeFlag = 0;
            kf->SkipEq5 = FALSE; // step-5 is cov mat P updating
        }
        else
        {
            //  残差未通过卡方检验 仅预测
            //  xhat(k) = xhat'(k)
            //  P(k) = P'(k)
            memcpy(kf->xhat_data, kf->xhatminus_data, sizeof_float * kf->xhatSize);
            memcpy(kf->P_data, kf->Pminus_data, sizeof_float * kf->xhatSize * kf->xhatSize);
            kf->SkipEq5 = TRUE; // part5 is P updating
            return;
        }
    }
    else // if divergent or rk is not that big/acceptable,use adaptive gain
    {
        // scale adaptive,rk越小则增益越大,否则更相信预测值
        if (QEKF_INS.ChiSquare_Data[0] > 0.1f * QEKF_INS.ChiSquareTestThreshold && QEKF_INS.ConvergeFlag)
        {
            QEKF_INS.AdaptiveGainScale = (QEKF_INS.ChiSquareTestThreshold - QEKF_INS.ChiSquare_Data[0]) / (0.9f * QEKF_INS.ChiSquareTestThreshold);
        }
        else
        {
            QEKF_INS.AdaptiveGainScale = 1;
        }
        QEKF_INS.ErrorCount = 0;
        kf->SkipEq5 = FALSE;
    }
     
    // cal kf-gain K
    kf->temp_matrix.numRows = kf->Pminus.numRows;
    kf->temp_matrix.numCols = kf->HT.numCols;
    kf->MatStatus = Matrix_Multiply(&kf->Pminus, &kf->HT, &kf->temp_matrix); // temp_matrix = P'(k)·HT
    kf->MatStatus = Matrix_Multiply(&kf->temp_matrix, &kf->temp_matrix1, &kf->K);
		 
     
    // implement adaptive
    for (uint8_t i = 0; i < kf->K.numRows * kf->K.numCols; i++)
    {
        kf->K_data[i] *= QEKF_INS.AdaptiveGainScale;
    }
    kf->temp_vector.numRows = kf->K.numRows;
    kf->temp_vector.numCols = 1;
    kf->MatStatus = Matrix_Multiply(&kf->K, &kf->temp_vector1, &kf->temp_vector); // temp_vector = K(k)·(z(k) - H·xhat'(k))

    // 零漂修正限幅,一般不会有过大的漂移
    if (QEKF_INS.ConvergeFlag)
    {
        for (uint8_t i = 4; i < 6; i++)
        {
            if (kf->temp_vector.pData[i] > 1e-2f * QEKF_INS.dt)
            {
                kf->temp_vector.pData[i] = 1e-2f * QEKF_INS.dt;
            }
            if (kf->temp_vector.pData[i] < -1e-2f * QEKF_INS.dt)
            {
                kf->temp_vector.pData[i] = -1e-2f * QEKF_INS.dt;
            }
        }
    }

    // 不修正yaw轴数据
    kf->temp_vector.pData[3] = 0;
    kf->MatStatus = Matrix_Add(&kf->xhatminus, &kf->temp_vector, &kf->xhat);
}

/**
 * @brief EKF观测环节,其实就是把数据复制一下
 *
 * @param kf kf类型定义
 */
static void IMU_QuaternionEKF_Observe(KalmanFilter_t *kf)
{
    memcpy(IMU_QuaternionEKF_P, kf->P_data, sizeof(IMU_QuaternionEKF_P));
    memcpy(IMU_QuaternionEKF_K, kf->K_data, sizeof(IMU_QuaternionEKF_K));
    memcpy(IMU_QuaternionEKF_H, kf->H_data, sizeof(IMU_QuaternionEKF_H));
}

/**
 * @brief          Transform 3dvector from BodyFrame to EarthFrame
 * @param[1]       vector in BodyFrame
 * @param[2]       vector in EarthFrame
 * @param[3]       quaternion
 */
void BodyFrameToEarthFrame(float *vecBF, float *vecEF, float *q)
{
    vecEF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecBF[0] +
                       (q[1] * q[2] - q[0] * q[3]) * vecBF[1] +
                       (q[1] * q[3] + q[0] * q[2]) * vecBF[2]);

    vecEF[1] = 2.0f * ((q[1] * q[2] + q[0] * q[3]) * vecBF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecBF[1] +
                       (q[2] * q[3] - q[0] * q[1]) * vecBF[2]);

    vecEF[2] = 2.0f * ((q[1] * q[3] - q[0] * q[2]) * vecBF[0] +
                       (q[2] * q[3] + q[0] * q[1]) * vecBF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecBF[2]);
}

/**
 * @brief          Transform 3dvector from EarthFrame to BodyFrame
 * @param[1]       vector in EarthFrame
 * @param[2]       vector in BodyFrame
 * @param[3]       quaternion
 */
void EarthFrameToBodyFrame(float *vecEF, float *vecBF, float *q)
{
    vecBF[0] = 2.0f * ((0.5f - q[2] * q[2] - q[3] * q[3]) * vecEF[0] +
                       (q[1] * q[2] + q[0] * q[3]) * vecEF[1] +
                       (q[1] * q[3] - q[0] * q[2]) * vecEF[2]);

    vecBF[1] = 2.0f * ((q[1] * q[2] - q[0] * q[3]) * vecEF[0] +
                       (0.5f - q[1] * q[1] - q[3] * q[3]) * vecEF[1] +
                       (q[2] * q[3] + q[0] * q[1]) * vecEF[2]);

    vecBF[2] = 2.0f * ((q[1] * q[3] + q[0] * q[2]) * vecEF[0] +
                       (q[2] * q[3] - q[0] * q[1]) * vecEF[1] +
                       (0.5f - q[1] * q[1] - q[2] * q[2]) * vecEF[2]);
}
/**
 * @brief 自定义1/sqrt(x),速度更快
 *
 * @param x x
 * @return float
 */
static float invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f375a86 - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}
