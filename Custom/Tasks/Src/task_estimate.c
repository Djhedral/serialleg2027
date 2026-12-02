/*
 * @file  task_estimate.c
 * @brief 状态估计任务：把 IMU 和电机反馈整理成整车可用的 estimateData。
 *
 * 产出的 estimateData 是全局唯一的"整车状态快照"，只有本文件写，别人只读：
 *   姿态        pitch / roll（弧度）、yaw（度）+ 三轴角速度
 *   轮速        wheel_speed（m/s）
 *   腿关节      4 个髋关节角 + 角速度（五连杆坐标）
 *   里程计      odometry（m）
 *
 * 两条数据通路：
 *   ① INS_task（优先级 7）在 IMU 数据就绪时调 imu_update()：跑四元数 EKF、算运动加速度
 *   ② 本任务的 task_estimate 被 INS_task 通知后跑：整理姿态单位、算关节角、轮速卡尔曼、
 *      倒地检测与自动恢复，最后（按分频）通知控制任务
 *
 * 注意单位：EKF 输出的是"度"，但控制层要"弧度"，所以下面 IMU_PIT 系列宏直接取 EKF 的值，
 * 再由 estimate_data_update 统一换算——改单位一定从这里改，不要在业务代码里乘 57.3。
 */
#include "task_estimate.h"

#include <string.h>
#include "BMI088driver.h"
#include "QuaternionEKF.h"
#include "bsp_dwt.h"
#include "task_control_internal.h"
#include "robot_profile.h"

/* EKF 结果的快捷取法。注意 Gyro 数组的顺序是 [pitch, roll, yaw] 而不是常见的 XYZ */
#define IMU_PIT QEKF_INS.Pitch
#define IMU_YAW QEKF_INS.Yaw
#define IMU_ROL QEKF_INS.Roll
#define IMU_PIT_W QEKF_INS.Gyro[0]
#define IMU_ROL_W QEKF_INS.Gyro[1]
#define IMU_YAW_W QEKF_INS.Gyro[2]

/* 髋电机零点与摆角零点：上电时从机型表拷过来，之后整机都用这两个量做坐标换算 */
static float hipmotor_offset[4] = {0.0f};
float th0offset_ = 0.0f;

/* 地球系重力向量（m/s²），用来从加速度里扣掉重力、得到"真实运动加速度" */
static float gravity[3] = {0.0f, 0.0f, 9.79f};

/* 全局状态：chassisPose（与云台板的相对姿态）、estimateData（主产物）、
   vWheel（轮速卡尔曼）、Yaw（云台 yaw 电机反馈） */
ChassisPose chassisPose = {0};
estimate_data_t estimateData;
KalmanFilter_t vWheel;
RM6020Typedef Yaw;

/* 云台 yaw 机械角的四个"朝向补偿"值，按机器人朝向（前/后/左/右）选一个用 */
const float yaw_mec_angle_offset[4] = {90.0f, -90.0f, 0.0f, 180.0f};

/* IMU 加热温控 PID、姿态平滑滤波（0.01 系数 + 0.48 权重，抹掉高频抖动） */
static pid_t Heat;
static smooth_filter_t filter_imu_pitch;
static smooth_filter_t filter_imu_roll;

/* ---- 倒地自动恢复的阈值（语义见 docs/auto_rollover_recover.md）----
   FALL_PITCH      俯仰超过 50° 且持续 100 拍，认定倒了
   UPRIGHT_PITCH   回到 24° 以内算"扶正了"
   GYRO_STABLE     三轴角速度都小于 5°/s 才算"不晃了"
   CONFIRM_TICKS   连续多少拍满足才动作（防抖）
   GYRO_STABLE_TICKS / EXIT_TIMEOUT_TICKS  稳定 250 拍或最多等 600 拍就发起恢复 */
#define AUTO_RECOVER_FALL_PITCH_RAD DEGREE_TO_RAD(50.0f)
#define AUTO_RECOVER_UPRIGHT_PITCH_RAD DEGREE_TO_RAD(24.0f)
#define AUTO_RECOVER_GYRO_STABLE_RADPS DEGREE_TO_RAD(5.0f)
#define AUTO_RECOVER_FALL_CONFIRM_TICKS 100U
#define AUTO_RECOVER_GYRO_STABLE_TICKS 250U
#define AUTO_RECOVER_EXIT_TIMEOUT_TICKS 600U

static void estimate_data_update(estimate_data_t *data);
static void auto_rollover_recover_update(const estimate_data_t *data);
static uint8_t auto_rollover_gyro_stable(const estimate_data_t *data);
static void vWheel_init(void);
static void vWheel_Filter(KalmanFilter_t *kf, estimate_data_t *es_data);
static void estimate_profile_apply(void);

/* 估计任务主体：不是定时唤醒，而是被 INS_task 每收一帧 IMU 就叫醒一次（1 kHz）。
   初始化里几个细节：
     odometry_max = 0.34 m   里程计超过这个值就当异常（打滑/被抬起来），防止积分跑飞
     Heat 这个 PID           给 IMU 加热电阻控温（kp=1000, ki=20, 输出上限 1990）
     filter_imu_*            姿态角一阶平滑，压掉 EKF 输出的细小抖动
     IMU_QuaternionEKF_Init  参数含义见 QuaternionEKF.c；这里的 0.9998 是渐消记忆系数
   循环末尾按 CONTROL_TASK_NOTIFY_DECIMATION 分频通知控制任务（默认 1，即每拍都通知）。 */
void task_estimate(void *parameter)
{
    uint8_t control_notify_div = 0U;

    (void)parameter;

    estimate_profile_apply();
    estimateData.odometry_max = 0.34f;
    pid_initialize(&Heat, 1000, 20, 0, 200, 1990);
    smooth_filter_initialize(&filter_imu_pitch, 0.01f, 0.48f);
    smooth_filter_initialize(&filter_imu_roll, 0.01f, 0.48f);

    vWheel_init();
    IMU_QuaternionEKF_Init(10, IMU_SAMPLE_PERIOD_S, 10000000, 0.9998f, 0);
    estimateData.DWT_count = DWT->CYCCNT;
    estimateData.dt = ESTIMATE_TASK_PERIOD_S;
    estimateData.ins_dt = IMU_SAMPLE_PERIOD_S;
    (void)ulTaskNotifyTake(pdTRUE, 0U);

    while (1) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
#ifdef MONITOR
        TaskMonitor.frame.estimate++;
#endif
        (void)runtime_task_period_sample(&RuntimeMonitor.estimate_task,
                                         &RuntimeMonitor.estimate_task_probe,
                                         ESTIMATE_TASK_PERIOD_S);
        estimate_data_update(&estimateData);
        vWheel_Filter(&vWheel, &estimateData);
        if (++control_notify_div >= CONTROL_TASK_NOTIFY_DECIMATION) {
            control_notify_div = 0U;
            if (TaskHandle_Control != NULL) {
                xTaskNotifyGive(TaskHandle_Control);
            }
        }
    }
}

/* 机型相关参数只在上电时取一次：换了机型必须重启（运行中改 ID 不会热重载这里） */
static void estimate_profile_apply(void)
{
    const robot_profile_t *profile = RobotProfile_Get();

    memcpy(hipmotor_offset, profile->hipmotor_offset, sizeof(hipmotor_offset));
    th0offset_ = profile->th0offset;
}

/* IMU 到位就调（运行在 INS_task 上下文，优先级 7）：跑四元数 EKF + 算运动加速度。
 *
 * 两个容易看懵的点：
 *   ① 为什么要传负号：IMU 板装到车体上时坐标轴方向与机体不一致（x、z 反装），
 *      所以在送进 EKF 前统一取反，EKF 内部就按"机体 x 前 / y 左 / z 上"处理。
 *   ② 为什么要用 DWT 实测 dt：IMU 采样不是理想等间隔，直接用标称 1 ms 会让姿态漂。
 *      第一拍没有历史计数，先退回标称值。 */
void imu_update(void)
{
    static uint32_t ins_dwt_count = 0;
    static uint8_t ins_dwt_ready = 0U;
    float dt;
    float gravity_b[3];

    if (ins_dwt_ready == 0U) {
        ins_dwt_count = DWT->CYCCNT;
        dt = IMU_SAMPLE_PERIOD_S;
        ins_dwt_ready = 1U;
    } else {
        dt = DWT_GetDeltaT(&ins_dwt_count);
        if (dt <= 0.0f) {
            dt = IMU_SAMPLE_PERIOD_S;
        }
    }

    IMU_QuaternionEKF_Update(-bmi088_real_data.gyro[0], bmi088_real_data.gyro[1], -bmi088_real_data.gyro[2],
                             -bmi088_real_data.accel[0], bmi088_real_data.accel[1],-bmi088_real_data.accel[2], dt);
    estimateData.ins_dt = dt;

    EarthFrameToBodyFrame(gravity, gravity_b, QEKF_INS.q);
    for (uint8_t i = 0; i < 3; ++i) {
        QEKF_INS.MotionAccel_b[i] = QEKF_INS.Accel[i] - gravity_b[i];
    }
    BodyFrameToEarthFrame(QEKF_INS.MotionAccel_b, QEKF_INS.MotionAccel_n, QEKF_INS.q);
}

/* 把 EKF/电机反馈整理成 estimateData：
     姿态   EKF 出的是"度"，pitch 换算成弧度；roll 整体取反（装配方向导致）
     轮速   用"左右轮速差 / 2"得到等效线速度，再乘轮半径；
            只有 |速度| < 0.45 m/s 时才把里程计积分进去（高速时轮子打滑，积了也是错的）
     关节   4 个髋电机减零点再折到 ±π；右侧两个取反是为了让左右腿用同一套坐标系
     倒地   |pitch| > 50° 置 over_=1 并记住倒向；回到 24° 内清 over_ 并投 BACK_SIG */
static void estimate_data_update(estimate_data_t *data)
{
    data->dt = DWT_GetDeltaT(&data->DWT_count);
    if (data->dt <= 0.0f) {
        data->dt = ESTIMATE_TASK_PERIOD_S;
    }
    if (pClass->special_up || pClass->pitch_back) {
        chassisPose.yaw = yaw_mec_angle_offset[SystemState.forward];
    }

    /* 单位换算 + 取反：pitch 从度变弧度，roll 因为装配方向取负。
       下面两个 smooth_filter_update 只是平滑，不改单位 */
    data->imu.pitch = DEGREE_TO_RAD(IMU_PIT);
    data->imu.roll = -IMU_ROL;
    data->imu.pitch_w = smooth_filter_update(&filter_imu_pitch, IMU_PIT_W);
    data->imu.yaw_w = IMU_YAW_W;
    data->imu.roll_w = smooth_filter_update(&filter_imu_roll, -IMU_ROL_W);
    data->motor.yaw_mec_angle = Yaw.Mechanical_Angle;

#if HEADLESS_MODE
    system_d.yaw_d -= rcCmdData.val_ch2 / 1880.0f;
#else
    system_d.yaw_d -= rcCmdData.val_ch0 / 1880.0f;
#endif
    system_d.yaw_d = angle_limit(system_d.yaw_d, -180, 180);
    if (HEADLESS_MODE || RobotProfile_IsSentry()) {
        chassisPose.yaw = angle_limit(system_d.yaw_d - IMU_YAW - yaw_mec_angle_offset[SystemState.forward], -180, 180);
    }
    if (rcCmdData.level_switchR == RC_SW_UP) {
        system_d.yaw_d = IMU_YAW;
    }

    /* 等效前进速度 = (左轮速 − 右轮速)/2 × 轮半径。
       两个轮子对装在车体两侧，前进时转速符号相反，所以是"相减"；
       低速（<0.45 m/s）才累计里程计，高速打滑时积分没有意义 */
    data->motor.wheel_speed = (WheelMotor[WHEEL_LEFT].Super.speed - WheelMotor[WHEEL_RIGHT].Super.speed) / 2.0f * WHEEL_RADIUS;
    if (fabsf(data->motor.wheel_speed) < 0.45f) {
        data->odometry -= data->motor.wheel_speed * data->dt;
    }
    data->odometry = Limiter(data->odometry, estimateData.odometry_max);

    data->motor.joint_angle[LF] = angle_limit(HipMotor[LF].Super.angle - hipmotor_offset[LF], -PI, PI);
    data->motor.joint_angle[LB] = angle_limit(HipMotor[LB].Super.angle - hipmotor_offset[LB], -PI, PI);
    data->motor.joint_angle[RF] = -angle_limit(HipMotor[RF].Super.angle - hipmotor_offset[RF], -PI, PI);
    data->motor.joint_angle[RB] = -angle_limit(HipMotor[RB].Super.angle - hipmotor_offset[RB], -PI, PI);
    data->motor.phi1_w[LEFT] = HipMotor[LF].Super.speed;
    data->motor.phi1_w[RIGHT] = -HipMotor[RF].Super.speed;
    data->motor.phi2_w[LEFT] = HipMotor[LB].Super.speed;
    data->motor.phi2_w[RIGHT] = -HipMotor[RB].Super.speed;

    if (!pClass->over) {
        if (fabsf(data->imu.pitch) > AUTO_RECOVER_FALL_PITCH_RAD) {
            ((Class1 *)pClass)->over_ = 1;
            ((Class1 *)pClass)->pitch_dir = data->imu.pitch / fabsf(data->imu.pitch);
        } else if (fabsf(data->imu.pitch) < AUTO_RECOVER_UPRIGHT_PITCH_RAD) {
            ((Class1 *)pClass)->over_ = 0;
        }
    } else if (fabsf(data->imu.pitch) < AUTO_RECOVER_UPRIGHT_PITCH_RAD) {
        QACTIVE_POST(AO_Class1, Q_NEW(QEvt, BACK_SIG), NULL);
        ((Class1 *)pClass)->over_ = 0;
    }

    auto_rollover_recover_update(data);
}

/* 倒地自动恢复的状态机（细节见 docs/auto_rollover_recover.md）。要点：
     - 里面全是 static 的计数器/闩锁，属于"跨拍记忆"，只允许本任务改
     - 右拨杆上档 = 人工接管保护，立刻清空所有状态并返回，什么都不做
     - 触发后先投 SwitchR_up_SIG 进 CTRL_FALL，等姿态稳了再投 SwitchR_mid_SIG 走
       FALL → WAIT_GIMBAL → FALL2NORMAL → WAIT2MID → Stand 这条已有路径
     - recover_armed 是闩锁：一旦决定恢复，中途姿态抖一下也不会取消，避免反复横跳 */
static void auto_rollover_recover_update(const estimate_data_t *data)
{
    static uint16_t fall_confirm_ticks = 0U;
    static uint16_t gyro_stable_ticks = 0U;
    static uint16_t recover_armed_ticks = 0U;
    static uint8_t protect_posted = 0U;
    static uint8_t recover_posted = 0U;
    static uint8_t recover_armed = 0U;
    static int8_t recover_pitch_dir = 1;
    uint8_t fall_detected = (fabsf(data->imu.pitch) > AUTO_RECOVER_FALL_PITCH_RAD) ? 1U : 0U;
    uint8_t upright = (fabsf(data->imu.pitch) < AUTO_RECOVER_UPRIGHT_PITCH_RAD) ? 1U : 0U;

    if (rcCmdData.level_switchR == RC_SW_UP) {
        fall_confirm_ticks = 0U;
        gyro_stable_ticks = 0U;
        recover_armed_ticks = 0U;
        protect_posted = 0U;
        recover_posted = 0U;
        recover_armed = 0U;
        return;
    }

    if ((recover_posted != 0U) && (pClass->ctrl_mode != CTRL_FALL)) {
        fall_confirm_ticks = 0U;
        gyro_stable_ticks = 0U;
        recover_armed_ticks = 0U;
        protect_posted = 0U;
        recover_posted = 0U;
        recover_armed = 0U;
        return;
    }

    if ((recover_armed == 0U) && (upright != 0U)) {
        fall_confirm_ticks = 0U;
        gyro_stable_ticks = 0U;
        recover_armed_ticks = 0U;
        protect_posted = 0U;
        recover_posted = 0U;
        return;
    }

    if (pClass->over != 0U || pClass->ctrl_mode == CTRL_FALL2NORMAL) {
        gyro_stable_ticks = 0U;
        return;
    }

    if (recover_armed == 0U) {
        if (fall_detected == 0U) {
            gyro_stable_ticks = 0U;
            fall_confirm_ticks = 0U;
            return;
        }

        if (fall_confirm_ticks < AUTO_RECOVER_FALL_CONFIRM_TICKS) {
            ++fall_confirm_ticks;
            return;
        }

        recover_pitch_dir = (data->imu.pitch >= 0.0f) ? 1 : -1;

        if (pClass->ctrl_mode != CTRL_FALL) {
            gyro_stable_ticks = 0U;
            if (protect_posted == 0U) {
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, SwitchR_up_SIG), NULL);
                protect_posted = 1U;
                recover_armed = 1U;
                recover_armed_ticks = 0U;
            }
            return;
        }

        recover_armed = 1U;
        recover_armed_ticks = 0U;
    }

    if (pClass->ctrl_mode != CTRL_FALL) {
        gyro_stable_ticks = 0U;
        return;
    }

    if (recover_armed_ticks < 0xFFFFU) {
        ++recover_armed_ticks;
    }

    if (auto_rollover_gyro_stable(data) != 0U) {
        if (gyro_stable_ticks < AUTO_RECOVER_GYRO_STABLE_TICKS) {
            ++gyro_stable_ticks;
        }
    } else {
        gyro_stable_ticks = 0U;
    }

    if (((gyro_stable_ticks >= AUTO_RECOVER_GYRO_STABLE_TICKS) ||
         (recover_armed_ticks >= AUTO_RECOVER_EXIT_TIMEOUT_TICKS)) &&
        recover_posted == 0U) {
        ((Class1 *)pClass)->over_ = 1U;
        ((Class1 *)pClass)->pitch_dir = recover_pitch_dir;
        ((Class1 *)pClass)->locked = 0U;
        QACTIVE_POST(AO_Class1, Q_NEW(QEvt, SwitchR_mid_SIG), NULL);
        recover_posted = 1U;
    }
}

/* 判断"车已经不晃了"：三轴角速度绝对值都小于 5°/s 才算稳定。
   恢复流程里用它决定"现在可以翻回来了"。 */
static uint8_t auto_rollover_gyro_stable(const estimate_data_t *data)
{
    return (uint8_t)((fabsf(data->imu.pitch_w) < AUTO_RECOVER_GYRO_STABLE_RADPS) &&
                     (fabsf(data->imu.roll_w) < AUTO_RECOVER_GYRO_STABLE_RADPS) &&
                     (fabsf(data->imu.yaw_w) < AUTO_RECOVER_GYRO_STABLE_RADPS));
}

/* 轮速卡尔曼初始化：只用一个状态（轮速），测量就是上面的 wheel_speed。
   过程噪声/测量噪声是实车试出来的经验值，改之前先想清楚"滤波器变慢=响应迟钝、变快=抖动"。 */
static void vWheel_init(void)
{
    float F[4] = {1, 0, 0, 0.7f};
    float P[4] = {1, 0, 0, 1};
    float Q[4] = {0.008f, 0, 0, 0.30f};
    float H[2] = {1, 1};
    float B[2] = {1, 0};

    Kalman_Filter_Init(&vWheel, 2, 1, 1);
    memcpy(vWheel.F_data, F, sizeof_float * 4);
    memcpy(vWheel.P_data, P, sizeof_float * 4);
    memcpy(vWheel.Q_data, Q, sizeof_float * 4);
    memcpy(vWheel.H_data, H, sizeof_float * 2);
    memcpy(vWheel.HT_data, H, sizeof_float * 2);
    memcpy(vWheel.B_data, B, sizeof_float * 2);
}

/* 每拍跑一次卡尔曼，把滤波后的轮速写回 estimateData.motor.wheel_speed。
   为什么还要滤波：轮速来自 CAN 反馈，有量化误差和丢帧，直接拿去做速度环会抖。 */
static void vWheel_Filter(KalmanFilter_t *kf, estimate_data_t *es_data)
{
    matrix_t A_mat;
    matrix_t x_mat;
    matrix_t B_mat;
    matrix_t u_mat;
    matrix_t x_u_mat;
    float x_data;
    float x_u_data;
    float u[4];

    kf->MeasuredVector[0] = es_data->motor.wheel_speed;

    matrix_init(&A_mat, 1, LQR_NUM_STATE, A_data);
    matrix_init(&B_mat, 1, 4, B_data);
    matrix_init(&x_mat, 1, 1, &x_data);

    u[0] = WheelMotor[LEFT].Super.torque;
    u[1] = -WheelMotor[RIGHT].Super.torque;
    u[2] = new_modle.u[2];
    u[3] = new_modle.u[3];

    kf->H_data[1] = kf->HT_data[1] =
        Limiter(0.1f * (fabsf(WheelMotor[LEFT].Super.torque - new_modle.u[0]) +
                        fabsf(WheelMotor[RIGHT].Super.torque + new_modle.u[1])),
                0.0f);

    matrix_init(&u_mat, 4, 1, u);
    matrix_init(&x_u_mat, 1, 1, &x_u_data);

    matrix_mult(&A_mat, &new_modle.x_mat, &x_mat);
    matrix_mult(&B_mat, &u_mat, &x_u_mat);
    kf->ControlVector[0] = x_mat.pData[0];
    if (fabsf(kf->xhat_data[1]) <= 1.0f) {
        kf->ControlVector[0] += x_u_mat.pData[0];
    }
    Kalman_Filter_Update(kf);
}
