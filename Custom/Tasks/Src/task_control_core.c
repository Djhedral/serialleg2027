/*
 * @file  task_control_core.c
 * @brief 控制链的"算什么"部分：状态组装、LQR、腿长/腿力、髋力矩、动作时序。
 *
 * 这个文件是整车控制的核心，也是最长的一个。建议按下面顺序读：
 *   ① 全局对象（本文件顶部的 system_d / new_modle / Planar5Rod / WheelMotor / HipMotor）
 *   ② controller_initialize / motor_initialize     上电初始化
 *   ③ system_estimate                              每拍把传感器数据拼成 10 个状态
 *   ④ system_update                                主链：模型 → 功率 → 平衡 → 轮/腿/髋 → 动作
 *   ⑤ 各子环节（balance_controller_update / leg_target_update / leg_force_update /
 *      hip_workspace_output_update / stage_jump_update ...）
 *   ⑥ 辅助与调试（地形 roll 补偿、飞坡、软限位、调试帧）
 *
 * 一句话理解整条链：
 *   状态 → 查一条"随腿长变化"的增益表 K → 算出"两个轮子多大力矩 + 两条腿多大推力"
 *   → 再把腿的推力通过五连杆的雅可比换算成 4 个髋电机的力矩 → 交给输出层限幅下发。
 *
 * 改这里要小心：本文件几乎每一步都会影响整车稳定性，改完必须实车验证（悬空→落地→跑动）。
 */
#include "task_control_internal.h"
#include "task_decision_internal.h"
#include "BMI088driver.h"
#include "stm32h7xx.h"
#include "robot_profile.h"
#include "can_driver.h"
#include <math.h>

/* 控制侧运行期状态（成员含义见 task_control_internal.h），唯一定义点 */
control_runtime_t g_control_runtime = {0};

/* 全局对象：new_modle 是 LQR 实例（K/x/x_d/u 都在里面），system_d 是目标，
   Planar5Rod[2] 是左右腿的五连杆状态，WheelMotor[2]/HipMotor[4] 是电机反馈 */
lqr_t new_modle;
system_d_t system_d;
planar_five_rod_t Planar5Rod[2];
RM3508_Type WheelMotor[2];
Mit_Motor_t HipMotor[4];

/* 超级电容反馈（pSuperCap 是指向它的只读指针，其他地方都通过这个指针读） */
SuperCapacity superCapacity;
SuperCapacity const *pSuperCap = &superCapacity;

/* boost 是一个"短时加速请求"的标志，由决策层置位、灯效用一次就清 */
uint32_t boost = 0U;

extern float th0offset_;
extern float distance;
extern float distance_uart10;

/* 控制调试帧的串口发送开关：0 = 不往 USART10 发（当前默认关闭，避免占用串口带宽）。
   调试时改成 1 再编译，配合 tools/capture_usart10_log.ps1 抓数据。 */
#define CONTROL_DEBUG_UART10_TX_ENABLE 0U

/* 地形 roll 补偿的中间量：force_dev 是左右需要的支撑力差，
   left/right_target 是两条腿各自的目标腿长 */
typedef struct {
    float force_dev;
    float left_target;
    float right_target;
} leg_roll_comp_t;

/* Main control pipeline */
static void control_model_prepare(float leg_length);
static uint8_t wheel_control_is_suppressed(void);
static void fly_outputs_clear(void);
static void balance_controller_update(void);
static void action_velocity_target_update(void);
static void normal2fall_target_update(void);
static void odometry_integrator_update(void);
static void lqr_or_manual_output_update(void);
static void fall2normal_output_update(void);
static float fall2normal_rotate_scale(void);
static float fall2normal_rotate_leg_scale(uint8_t side, float diff_scale);

/* Output and jump stages */
static void wheel_motor_torque_update(uint8_t wheel_control_suppressed);
static void stage_jump_update(void);
static void leg_target_update(void);
static float leg_projection_th_target(float leg_length);
static void leg_projection_roll_bias_apply(float left_length, float right_length,
                                           float *left_target, float *right_target);
static void hip_workspace_output_update(void);
static void soft_limit_climb_guard_update(void);
static uint8_t soft_limit_climb_can_start(void);
static uint8_t soft_limit_climb_action_active(void);
static float soft_limit_climb_world_swing_abs(uint8_t side);
static float soft_limit_climb_support_height_diff(void);
static uint8_t soft_limit_climb_swing_side(float left_abs, float right_abs);
static float pitch_expected_angle_limit(float target);

/* Leg force and roll compensation */
static void leg_force_update(float leg_length);
static float leg_force_calculate(uint8_t side, const leg_roll_comp_t *roll_comp);
static float leg_length_pd_update(pid_t *pid, float error);
static leg_roll_comp_t leg_roll_comp_build(float leg_length);
static uint8_t leg_roll_terrain_is_disabled(void);
static void leg_roll_targets_limit(float *left_target, float *right_target);
static float leg_body_support_force(uint8_t side);
static void jump_leg_force_override(float roll_force_dev);

/* Navigation and terrain estimation */
void navigation_flyslope_update(void);
void navigation_flyslope_request(void);
static void navigation_flyslope_start(float leg_length_real);
static void navigation_flyslope_reset_state(void);
static void wheel_pid_reset(pid_t *pid);
static void wheel_control_reset(void);
static uint8_t soft_limit_climb_current_action(void);
static float soft_limit_climb_step_hip_torque(uint8_t side, const ClimbProfile_t *climb_profile);
static void terrain_roll_update(void);
static uint8_t action_wait_active(void);
static uint8_t action_wait_takeover_enabled(void);
static float action_wait_target_speed(void);
static float action_jump_approach_speed(void);
static float action_jump_approach_speed_max(void);
static float action_climb_seek_speed(void);
static uint8_t jump_approach_takeover_enabled(void);
#if CONTROL_DEBUG_UART10_TX_ENABLE
static int16_t ControlDebugScaleI16(float value, float scale);
static uint16_t ControlDebugScaleU16(float value, float scale);
static int8_t ControlDebugScaleI8(float value, float scale);
static uint8_t ControlDebugScaleU8(float value, float scale);
static void ControlDebugPutU16Le(uint8_t *buffer, uint16_t *offset, uint16_t value);
static uint8_t ControlDebugChecksum(const uint8_t *buffer, uint16_t len);
#endif

static const float FALL2NORMAL_ROTATE_SPEED = 1.0f;
static const float FALL2NORMAL_ROTATE_FEEDFORWARD = 22.0f;
static const float FALL2NORMAL_ROTATE_DIFF_SLOW_START = DEGREE_TO_RAD(25.0f);
static const float FALL2NORMAL_ROTATE_DIFF_SLOW_FULL = DEGREE_TO_RAD(45.0f);
static const float FALL2NORMAL_ROTATE_MIN_SCALE = 0.35f;
static const float FALL2NORMAL_ROTATE_UNSCALED_ANGLE = DEGREE_TO_RAD(90.0f);
static const float JUMP_LEG_SWING_TARGET_ANGLE = DEGREE_TO_RAD(0.0f);
static float PITCH_EXPECT_LIMIT_K = DEGREE_TO_RAD(5.0f);
static float PITCH_EXPECT_LIMIT_B = DEGREE_TO_RAD(35.0f);
static const float TERRAIN_ROLL_YAW_RATE_DISABLE_TH = 1.5f;
static const float TERRAIN_ROLL_TURN_DECAY = 0.95f;
static const float LEG_PROJECTION_ROLL_BIAS_LENGTH_DIFF_M = 0.10f;
static const float LEG_PROJECTION_ROLL_BIAS_RAD = 0.05f;
static const float SOFT_LIMIT_CLIMB_TRIGGER_RAD = DEGREE_TO_RAD(20.0f);
static const float SOFT_LIMIT_CLIMB_RELEASE_RAD = DEGREE_TO_RAD(12.0f);
static const float CLIMB_HIP_SWING_KP = 20.0f;
static const float CLIMB_HIP_SWING_KD = 3.0f;
static const float CLIMB_HIP_SWING_LIMIT = 20.0f;
static const float SOFT_LIMIT_CLIMB_SWING_TARGET_RAD = DEGREE_TO_RAD(-30.0f);
static const float SOFT_LIMIT_CLIMB_SUPPORT_HEIGHT_DIFF_M = 0.10f;
static const uint8_t SOFT_LIMIT_CLIMB_ENABLE = 0U;
static const uint16_t SOFT_LIMIT_CLIMB_CONFIRM_TICKS = 20U;
static const uint16_t SOFT_LIMIT_CLIMB_COOLDOWN_TICKS = 300U;
#define SOFT_LIMIT_CLIMB_ACTION_ID CLIMB_ACT_SOFT_LIMIT

static uint16_t ClimbDesireTicks = 0U;
static uint8_t ClimbTriggerReadyPrev = 0U;
static uint8_t JumpApproachSignalLatched = 0U;

static uint8_t jump_distance_in_window(float measured_distance, float distance_min, float distance_max)
{
    return (uint8_t)((measured_distance > 0.0f) &&
                     (measured_distance > distance_min) &&
                     (measured_distance < distance_max));
}

static uint8_t jump_any_distance_in_window(float distance_min, float distance_max)
{
    return (uint8_t)((jump_distance_in_window(distance, distance_min, distance_max) != 0U) ||
                     (jump_distance_in_window(distance_uart10, distance_min, distance_max) != 0U));
}

static uint8_t jump_distance_near_or_inside(float measured_distance, float near_distance)
{
    return (uint8_t)((measured_distance > 0.0f) && (measured_distance <= near_distance));
}

static uint8_t jump_any_distance_near_or_inside(float near_distance)
{
    return (uint8_t)((jump_distance_near_or_inside(distance, near_distance) != 0U) ||
                     (jump_distance_near_or_inside(distance_uart10, near_distance) != 0U));
}

static uint8_t jump_distance_too_near(float measured_distance, float distance_min)
{
    return (uint8_t)((measured_distance > 0.0f) && (measured_distance < distance_min));
}

static uint8_t jump_any_distance_too_near(float distance_min)
{
    return (uint8_t)((jump_distance_too_near(distance, distance_min) != 0U) ||
                     (jump_distance_too_near(distance_uart10, distance_min) != 0U));
}

/* 上电初始化（在 task_control 循环之前调用一次）：
   应用机型参数表 → 初始化 LQR 与各 PID/LTD 实例 → 建腿长档位目标 → 重置电机与状态。
   注意：这里拿到的腿长/体重等都是"上电这一刻"的机型值，运行中换机型要重启。 */
void controller_initialize(void)
{
    const robot_profile_t *profile = RobotProfile_Get();
    matrix_data_t x_[LQR_NUM_STATE_I] = {0};
    matrix_data_t u_[LQR_NUM_OUTPUT] = {0};
    matrix_data_t x_d_[LQR_NUM_STATE_I] = {0};
    matrix_data_t e_[LQR_NUM_STATE_I] = {0};

    Param_ApplyRobotProfile();
    lqr_initialize(&new_modle, LQR_NUM_STATE_I, LQR_NUM_OUTPUT, K_data, x_, u_, x_d_, e_);

    pid_initialize(&WheelTorqueInt[LEFT], 1, 0.01f, 0, 0.0f, 13);
    pid_initialize(&WheelTorqueInt[RIGHT], 1, 0.01f, 0, 0.0f, 13);
    pfr_initialize(&Planar5Rod[LEFT]);
    pfr_initialize(&Planar5Rod[RIGHT]);
    pid_initialize(&LegCtrl[LEFT], SPRING_K, 5.5f, 0, 10, 600);
    pid_initialize(&LegCtrl[RIGHT], SPRING_K, 5.5f, 0, 10, 600);
    pid_initialize(&Roll_AngleCtrl, 20, 0.0, -15, 40, 100);
    TerrainRollMeas = 0.0f;
    TerrainRollHat = 0.0f;
    LTDInitialize(&leg_ltd[LEFT], 37, Controltask_delay, 0, 0);
    LTDInitialize(&leg_ltd[RIGHT], 37, Controltask_delay, 0, 0);
		LTDInitialize(&Fall_ltd, 10.0, Controltask_delay, -3.14, 3.14);
    memcpy(system_d.leg_length_d, profile->leg_length, sizeof(system_d.leg_length_d));

    powerlimit = 45U;
    PowerActualW = VAL_MAX(superCapacity.real_power, 0.0f);
    PowerAllowedW = 45.0f;
    PowerBufferBonusW = 0.0f;
    PowerPhasePredictW = 0.0f;
    PowerCapOnline = 0U;
    WheelCmdApplied[LEFT] = 0.0f;
    WheelCmdApplied[RIGHT] = 0.0f;
    ClimbDesireTicks = 0U;
    ClimbTriggerReadyPrev = 0U;
    JumpApproachSignalLatched = 0U;
    SoftLimitClimbSwingAbs[LEFT] = 0.0f;
    SoftLimitClimbSwingAbs[RIGHT] = 0.0f;
    SoftLimitClimbTriggerRad = SOFT_LIMIT_CLIMB_TRIGGER_RAD;
    SoftLimitClimbSupportHeightDiffM = 0.0f;
    SoftLimitClimbSupportHeightThresholdM = SOFT_LIMIT_CLIMB_SUPPORT_HEIGHT_DIFF_M;
    SoftLimitClimbConfirmTicks = 0U;
    SoftLimitClimbCooldownTicks = 0U;
    SoftLimitClimbTriggerCount = 0U;
    SoftLimitClimbLatched = 0U;
    SoftLimitClimbTriggerSide = 0U;

    Spring_Gamma = 0.3f * sqrtf(2.0f * SPRING_K * BODY_WEIGHT / 9.8f);
    navigation_flyslope_reset_state();
}
/* 电机对象初始化：给轮/髋电机建立反馈结构、清状态与时间戳。
   这一步不做 CAN 通信，只是把软件对象准备好。 */
void motor_initialize(void)
{
    for (int i = 0; i < 4; ++i) {
        memset(&HipMotor[i].para, 0, sizeof(HipMotor[i].para));
    }
    HipMotor[LF].para.id = LF + 1U;
    HipMotor[LB].para.id = LB + 1U;
    HipMotor[RF].para.id = RF + 1U;
    HipMotor[RB].para.id = RB + 1U;
}

static int is_around(float value, float mid, float range)
{
    return (value > mid - range && value < mid + range) ? 1 : 0;
}

static int is_between(float value, float upper, float lower)
{
    return (value > lower && value < upper) ? 1 : 0;
}

static uint8_t gimbal_yaw_is_back(float yaw_d)
{
    const float yaw_abs_d = fabsf(yaw_d);

    return (uint8_t)((yaw_abs_d < 5.0f ||
                      is_between(yaw_abs_d, 180.0f, 175.0f)) ? 1U : 0U);
}

static uint8_t sentry_gimbal_back_ready(void)
{
    GimbalPoseInfo gimbal_pose;

    if (GimbalPoseInfo_GetSnapshot(&gimbal_pose, xTaskGetTickCount()) == 0U) {
        return 0U;
    }

    return gimbal_yaw_is_back(gimbal_pose.yaw);
}

static float control_period_s(void)
{
    float dt = TaskCon;

    if (dt <= 0.0f) {
        dt = Controltask_delay;
    }

    return dt;
}

static void control_period_sync(float dt)
{
    leg_ltd[LEFT].h = dt;
    leg_ltd[RIGHT].h = dt;
    Fall_ltd.h = dt;
}

/* 每拍第一步：把 estimateData 和电机反馈拼成 LQR 需要的 10 个状态
   （顺序见 controller.h 的 state_enum_t：TH0/DTH0/TH1/DTH1/VEL/YAW/DYAW/PIT/DPIT/INT），
   同时更新腿长相关的中间量、里程计积分、以及"这一拍该用什么腿长"。
   注意：只填数据，不发指令；真正算输出在 system_update 里。 */
void system_estimate(void)
{
    float control_dt = control_period_s();
    float xbuffer[LQR_NUM_STATE_I] = {0};

    control_period_sync(control_dt);
    xbuffer[TH0] = angle_limit(-(Planar5Rod[LEFT].phi0 - estimateData.imu.pitch), -PI, PI);
    xbuffer[DTH0] = Planar5Rod[LEFT].phi0_w + estimateData.imu.pitch_w;
    xbuffer[TH1] = angle_limit(-(Planar5Rod[RIGHT].phi0 - estimateData.imu.pitch), -PI, PI);
    xbuffer[DTH1] = Planar5Rod[RIGHT].phi0_w + estimateData.imu.pitch_w;
    xbuffer[VEL] = estimateData.motor.wheel_speed;
    xbuffer[YAW] = 0;
    xbuffer[DYAW] = estimateData.imu.yaw_w;
    xbuffer[PIT] = estimateData.imu.pitch;
    xbuffer[DPIT] = estimateData.imu.pitch_w;

    filiter_accel = 0.99f * filiter_accel + 0.01f * QEKF_INS.Accel[2];

    lqr_setX(&new_modle, xbuffer);
    if (RobotProfile_IsSentry()) {
        Planar5Rod[LEFT].th[2] = estimateData.motor.joint_angle[LF];
        Planar5Rod[LEFT].th[1] = estimateData.motor.joint_angle[LB];
        Planar5Rod[LEFT].th_[2] = estimateData.motor.phi1_w[LEFT];
        Planar5Rod[LEFT].th_[1] = estimateData.motor.phi2_w[LEFT];
        Planar5Rod[RIGHT].th[2] = estimateData.motor.joint_angle[RF];
        Planar5Rod[RIGHT].th[1] = estimateData.motor.joint_angle[RB];
        Planar5Rod[RIGHT].th_[2] = estimateData.motor.phi1_w[RIGHT];
        Planar5Rod[RIGHT].th_[1] = estimateData.motor.phi2_w[RIGHT];
    } else {
        Planar5Rod[LEFT].th[2] = estimateData.motor.joint_angle[LB];
        Planar5Rod[LEFT].th[1] = estimateData.motor.joint_angle[LF];
        Planar5Rod[LEFT].th_[2] = estimateData.motor.phi2_w[LEFT];
        Planar5Rod[LEFT].th_[1] = estimateData.motor.phi1_w[LEFT];
        Planar5Rod[RIGHT].th[2] = estimateData.motor.joint_angle[RB];
        Planar5Rod[RIGHT].th[1] = estimateData.motor.joint_angle[RF];
        Planar5Rod[RIGHT].th_[2] = estimateData.motor.phi2_w[RIGHT];
        Planar5Rod[RIGHT].th_[1] = estimateData.motor.phi1_w[RIGHT];
    }

    pfr_forward_kinematic(&Planar5Rod[LEFT]);


    pfr_forward_kinematic(&Planar5Rod[RIGHT]);
    terrain_roll_update();

    ((Class1 *)pClass)->gimbal_back = RobotProfile_IsSentry() ?
        sentry_gimbal_back_ready() :
        gimbal_yaw_is_back(chassisPose.yaw);
}

/* 调试帧发送：把关键状态打包成定长帧从 USART10 发出，给上位机画曲线。
   受 CONTROL_DEBUG_UART10_TX_ENABLE 开关控制（默认关），且按 CONTROL_DEBUG_TX_DECIMATION 分频。
   帧格式与校验见下面几个 ControlDebug* 辅助函数。 */
void control_debug_transmit(void)
{
#if CONTROL_DEBUG_UART10_TX_ENABLE
    enum {
        CONTROL_DEBUG_SOF0 = 0xABU,
        CONTROL_DEBUG_SOF1 = 0x5CU,
        CONTROL_DEBUG_FRAME_LEN = 40U
    };
    static uint8_t buffer[CONTROL_DEBUG_FRAME_LEN];
    static uint32_t tx_div = 0U;
    SuperCapacity cap_snapshot;
    uint16_t offset;

    if (++tx_div < CONTROL_DEBUG_TX_DECIMATION) {
        return;
    }
    tx_div = 0U;

    if (huart10.gState != HAL_UART_STATE_READY) {
        return;
    }

    taskENTER_CRITICAL();
    cap_snapshot = *pSuperCap;
    taskEXIT_CRITICAL();

    buffer[0] = (uint8_t)CONTROL_DEBUG_SOF0;
    buffer[1] = (uint8_t)CONTROL_DEBUG_SOF1;

    offset = 2U;
    ControlDebugPutU16Le(buffer, &offset, ControlDebugScaleU16(cap_snapshot.cap_volt, 100.0f));
    ControlDebugPutU16Le(buffer, &offset, ControlDebugScaleU16(cap_snapshot.power_limit, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)ControlDebugScaleI16(cap_snapshot.real_power, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, ControlDebugScaleU16(cap_snapshot.input_total_power, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)ControlDebugScaleI16(cap_snapshot.debug_target_cap_power, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)ControlDebugScaleI16(cap_snapshot.debug_cap_power, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)ControlDebugScaleI16(cap_snapshot.debug_in_power, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)ControlDebugScaleI16(cap_snapshot.debug_cloop, 1000.0f));
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)ControlDebugScaleI16(cap_snapshot.debug_vloop, 1000.0f));
    ControlDebugPutU16Le(buffer, &offset, ControlDebugScaleU16((float)ext_power_heat_data.buffer_energy, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)ControlDebugScaleI16(PowerActualW, 1.0f));
    ControlDebugPutU16Le(buffer, &offset, ControlDebugScaleU16(PowerAllowedW, 1.0f));

    buffer[offset++] = (uint8_t)ControlDebugScaleI8(cap_snapshot.debug_charge_current, 2.0f);
    buffer[offset++] = (uint8_t)ControlDebugScaleI8(cap_snapshot.debug_smoothed_charge_current, 2.0f);
    buffer[offset++] = (uint8_t)ControlDebugScaleI8(cap_snapshot.debug_cap_current, 2.0f);
    buffer[offset++] = ControlDebugScaleU8(cap_snapshot.debug_ratio, 255.0f);

    ControlDebugPutU16Le(buffer, &offset, (uint16_t)cap_snapshot.frame_counter);
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)cap_snapshot.debug_power_frame_counter);
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)cap_snapshot.debug_current_frame_counter);
    ControlDebugPutU16Le(buffer, &offset, (uint16_t)cap_snapshot.debug_loop_frame_counter);
    buffer[offset++] = (uint8_t)(cap_snapshot.debug_last_id & 0xFFU);
    buffer[offset] = ControlDebugChecksum(buffer, offset);

    HAL_UART_Transmit_DMA(&huart10, buffer, sizeof(buffer));
#endif
}

#if CONTROL_DEBUG_UART10_TX_ENABLE
static int16_t ControlDebugScaleI16(float value, float scale)
{
    float scaled = value * scale;

    if (scaled > 32767.0f) {
        return 32767;
    }
    if (scaled < -32768.0f) {
        return -32768;
    }
    return (int16_t)scaled;
}

static uint16_t ControlDebugScaleU16(float value, float scale)
{
    float scaled = value * scale;

    if (scaled > 65535.0f) {
        return 65535U;
    }
    if (scaled < 0.0f) {
        return 0U;
    }
    return (uint16_t)scaled;
}

static int8_t ControlDebugScaleI8(float value, float scale)
{
    float scaled = value * scale;

    if (scaled > 127.0f) {
        return 127;
    }
    if (scaled < -128.0f) {
        return -128;
    }
    return (int8_t)scaled;
}

static uint8_t ControlDebugScaleU8(float value, float scale)
{
    float scaled = value * scale;

    if (scaled > 255.0f) {
        return 255U;
    }
    if (scaled < 0.0f) {
        return 0U;
    }
    return (uint8_t)scaled;
}

static void ControlDebugPutU16Le(uint8_t *buffer, uint16_t *offset, uint16_t value)
{
    buffer[*offset] = (uint8_t)value;
    buffer[*offset + 1U] = (uint8_t)(value >> 8);
    *offset = (uint16_t)(*offset + 2U);
}

static uint8_t ControlDebugChecksum(const uint8_t *buffer, uint16_t len)
{
    uint8_t checksum = 0U;

    for (uint16_t i = 0U; i < len; ++i) {
        checksum ^= buffer[i];
    }

    return checksum;
}
#endif

/* 控制主链（顺序敏感，改之前先看下面每一步依赖什么）：
     模型准备 → 功率限制 → 软限位保护 → 平衡控制（LQR）→ 轮力矩
     → 跳跃阶段 → 腿长目标 → 髋力矩 → （由 system_output 下发）
   其中"平衡控制"和"腿长目标"都依赖拍内前面算出来的结果，
   所以不要为了"看起来整齐"重排这些调用。 */
void system_update(void)
{
    float leg_length = (Planar5Rod[LEFT].L0 + Planar5Rod[RIGHT].L0) / 2.0f;
    uint8_t wheel_control_suppressed;

    control_model_prepare(leg_length);
    power_limit();
    wheel_control_suppressed = wheel_control_is_suppressed();
    soft_limit_climb_guard_update();

    if (pClass->fly) {  
        fly_outputs_clear();
    } else {
        balance_controller_update();
    }

    wheel_motor_torque_update(wheel_control_suppressed);

    stage_jump_update();
    leg_target_update();
    hip_workspace_output_update();
}

static void control_model_prepare(float leg_length)
{
    navigation_flyslope_update();
    ((Class1 *)pClass)->length_mode = system_d.leg_length_mode;
    Generate_K(&new_modle, Poly_data, leg_length);
    Generate_A_(A_data, A_Poly_Data, leg_length);
    Generate_B_(B_data, B_Poly_Data, leg_length);
    pid_update_extd(&Roll_AngleCtrl, estimateData.imu.roll, estimateData.imu.roll_w);
}

static uint8_t wheel_control_is_suppressed(void)
{
    return (uint8_t)(
        (pClass->fly != 0U) ||
        (pClass->ctrl_mode == CTRL_FALL) ||
        (pClass->ctrl_mode == CTRL_NORMAL2FALL) ||
        (pClass->ctrl_mode == CTRL_FALL2NORMAL) ||
        (RefereeChassisPowerOutputEnabled() == 0U));
}

static void fly_outputs_clear(void)
{
    hipTorque[LEFT] = 0.0f;
    hipTorque[RIGHT] = 0.0f;
    wheelTorque[LEFT] = 0.0f;
    wheelTorque[RIGHT] = 0.0f;
}

/* 平衡控制主体：先用当前腿长重算增益 K，再算偏差 e = 目标 − 实际，
   得到 4 个输出（两个轮力矩 + 两个髋前馈力矩）。
   K 是"随腿长变化"的——腿越长越难控制，增益必须跟着变，这也是每拍都要 Generate_K 的原因。 */
static void balance_controller_update(void)
{
    action_velocity_target_update();
    system_d.lqr_xd[PIT] = pitch_expected_angle_limit(0.0f);
    lqr_setXd(&new_modle, system_d.lqr_xd);
    new_modle.x_d[PIT] = system_d.lqr_xd[PIT];
    normal2fall_target_update();
    odometry_integrator_update();
    lqr_update(&new_modle);
    lqr_or_manual_output_update();
}

static void action_velocity_target_update(void)
{
    if ((action_wait_active() != 0U) && (action_wait_takeover_enabled() != 0U)) {
        system_d.lqr_xd[VEL] = action_wait_target_speed();
        SetLegLength(MID);
    } else if ((pClass->jump_approach != 0U) && (jump_approach_takeover_enabled() != 0U)) {
        float approach_speed_target = action_jump_approach_speed();

        system_d.lqr_xd[VEL] = approach_speed_target;
        if (new_modle.x[VEL] > approach_speed_target) {
            system_d.lqr_xd[VEL] = approach_speed_target;
        }
        SetLegLength(MID);
    } else if (pClass->climb_step_desire != 0U) {
        float climb_seek_speed = action_climb_seek_speed();

        if (climb_seek_speed != 0.0f) {
            system_d.lqr_xd[VEL] = climb_seek_speed;
        }
    }
}

static void normal2fall_target_update(void)
{
    if (pClass->ctrl_mode == CTRL_NORMAL2FALL) {
        LTDUpdate(&Fall_ltd, -0.2f);
        new_modle.x_d[TH0] = Fall_ltd.x1;
        new_modle.x_d[TH1] = Fall_ltd.x1;
        new_modle.x[YAW] = system_d.lqr_xd[YAW];
        system_d.lqr_xd[DYAW] = 0.0f;
    } else {
        Fall_ltd.x1 = 0.0f;
        Fall_ltd.x2 = 0.0f;
    }
}

static void odometry_integrator_update(void)
{
    if (Class1_inst.no_input == 1U) {
        if (system_d.lqr_xd[VEL] == 0.0f) {
            new_modle.x[INT] = estimateData.odometry;
        }
    } else {
        estimateData.odometry = 0.0f;
    }
}

static void lqr_or_manual_output_update(void)
{
    wheelTorque[LEFT] = lqr_get_output(&new_modle, 0);
    wheelTorque[RIGHT] = lqr_get_output(&new_modle, 1);

    if (pClass->ctrl_mode == CTRL_FALL2NORMAL) {
        fall2normal_output_update();
    } else {
        hipTorque[LEFT] = lqr_get_output(&new_modle, 2);
        hipTorque[RIGHT] = lqr_get_output(&new_modle, 3);
        uping = 0U;
        judge_time[LEFT] = 0;
        judge_time[RIGHT] = 0;
        down_rotate_time[LEFT] = 0U;
        down_rotate_time[RIGHT] = 0U;
    }
}

static void fall2normal_output_update(void)
{
    if (pClass->rotate_leg) {
        float diff_scale = fall2normal_rotate_scale();
        float left_scale = fall2normal_rotate_leg_scale(LEFT, diff_scale);
        float right_scale = fall2normal_rotate_leg_scale(RIGHT, diff_scale);
        float left_target = FALL2NORMAL_ROTATE_SPEED * left_scale * pClass->pitch_dir;
        float right_target = FALL2NORMAL_ROTATE_SPEED * right_scale * pClass->pitch_dir;
        float left_feedforward = FALL2NORMAL_ROTATE_FEEDFORWARD * left_scale * pClass->pitch_dir;
        float right_feedforward = FALL2NORMAL_ROTATE_FEEDFORWARD * right_scale * pClass->pitch_dir;

        flitered_phi0_w[LEFT] = 0.83f * flitered_phi0_w[LEFT] + 0.17f * Planar5Rod[LEFT].phi0_w;
        flitered_phi0_w[RIGHT] = 0.83f * flitered_phi0_w[RIGHT] + 0.17f * Planar5Rod[RIGHT].phi0_w;
        hipTorque[LEFT] = Limiter(15.0f * (left_target - flitered_phi0_w[LEFT]) +
                                      left_feedforward,
                                  40);
        hipTorque[RIGHT] = Limiter(15.0f * (right_target - flitered_phi0_w[RIGHT]) +
                                       right_feedforward,
                                   40);
        frontfeed_phi0_w[LEFT] = left_feedforward;
        frontfeed_phi0_w[RIGHT] = right_feedforward;
        legForce[LEFT] = 60.0f;
        legForce[RIGHT] = 60.0f;
    } else if (pClass->lqrback) {
        if (uping == 0U) {
            hipTorque[LEFT] = Limiter(4.5f * angle_limit(0 - new_modle.x[TH0], 0, 2 * PI), 12) * !(always_rotate_judge[LEFT]);
            hipTorque[RIGHT] = Limiter(4.5f * angle_limit(0 - new_modle.x[TH1], 0, 2 * PI), 12) * !(always_rotate_judge[RIGHT]);
            legForce[LEFT] = 0.0f;
            legForce[RIGHT] = 0.0f;
        }

        if (fabsf(Planar5Rod[LEFT].phi0_w) < 0.01f) {
            judge_time[LEFT]++;
        } else {
            down_rotate_time[LEFT]++;
        }
        if (fabsf(Planar5Rod[RIGHT].phi0_w) < 0.01f) {
            judge_time[RIGHT]++;
        } else {
            down_rotate_time[RIGHT]++;
        }

        up_judge[LEFT] = judge_time[LEFT] > 40 ? 1U : 0U;
        up_judge[RIGHT] = judge_time[RIGHT] > 40 ? 1U : 0U;
        always_rotate_judge[LEFT] = down_rotate_time[LEFT] > 150 ? 1U : 0U;
        always_rotate_judge[RIGHT] = down_rotate_time[RIGHT] > 150 ? 1U : 0U;

        if ((up_judge[LEFT] && up_judge[RIGHT]) || uping) {
            legForce[LEFT] = (0.20f - Planar5Rod[LEFT].L0) * 2300.0f;
            legForce[RIGHT] = (0.20f - Planar5Rod[RIGHT].L0) * 2300.0f;
            hipTorque[LEFT] = 20.0f * angle_limit(-new_modle.x[TH0], -PI, PI);
            hipTorque[RIGHT] = 20.0f * angle_limit(-new_modle.x[TH1], -PI, PI);
            uping = 1U;
            judge_time[LEFT] = 0;
            judge_time[RIGHT] = 0;
        }
    } else {
        if (uping == 0U) {
            hipTorque[LEFT] = Limiter(6.0f * angle_limit(0 - new_modle.x[TH0], 0, 2 * PI) + 3.5f * (0 - new_modle.x[DTH0]), 12);
            hipTorque[RIGHT] = Limiter(6.0f * angle_limit(0 - new_modle.x[TH1], 0, 2 * PI) + 3.5f * (0 - new_modle.x[DTH1]), 12);
            legForce[LEFT] = 30.0f;
            legForce[RIGHT] = 30.0f;
        }

        if (fabsf(Planar5Rod[LEFT].phi0_w) < 0.1f) {
            judge_time[LEFT]++;
        }
        if (fabsf(Planar5Rod[RIGHT].phi0_w) < 0.1f) {
            judge_time[RIGHT]++;
        }

        up_judge[LEFT] = judge_time[LEFT] > 40 ? 1U : 0U;
        up_judge[RIGHT] = judge_time[RIGHT] > 40 ? 1U : 0U;
        if ((up_judge[LEFT] && up_judge[RIGHT]) || uping ||
            (is_between(Planar5Rod[LEFT].phi0_degree, 90, -20) &&
             is_between(Planar5Rod[RIGHT].phi0_degree, 90, -20))) {
            legForce[LEFT] = 1500 * (0.15f - Planar5Rod[LEFT].L0) + 20 * (0.0f - Planar5Rod[LEFT].L0_v);
            legForce[RIGHT] = 1500 * (0.15f - Planar5Rod[RIGHT].L0) + 20 * (0.0f - Planar5Rod[RIGHT].L0_v);
            hipTorque[LEFT] = Limiter(25.0f * angle_limit(0 - new_modle.x[TH0], -PI,PI) + 3.5f * (0 - new_modle.x[DTH0]), 20);
            hipTorque[RIGHT] = Limiter(25.0f * angle_limit(0 - new_modle.x[TH1], -PI,PI) + 3.5f * (0 - new_modle.x[DTH1]), 20);
            uping = 1U;
            judge_time[LEFT] = 0;
            judge_time[RIGHT] = 0;
        }

        if (fabsf(new_modle.x[TH1] + new_modle.x[TH0]) < DEGREE_TO_RAD(70) &&
            is_between(new_modle.x[TH0], DEGREE_TO_RAD(35), DEGREE_TO_RAD(-35)) &&
            is_between(new_modle.x[TH1], DEGREE_TO_RAD(35), DEGREE_TO_RAD(-35))) {
            QTimeEvt_disarm(&Class1_inst.timeEvt_stand);
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, TIM_STAND_SIG), NULL);
        }
    }
}

static float fall2normal_rotate_scale(void)
{
    float leg_angle_diff = fabsf(angle_limit(Planar5Rod[LEFT].phi0 - Planar5Rod[RIGHT].phi0,
                                             -PI,
                                             PI));
    float slow_progress = float_constrain(
        (leg_angle_diff - FALL2NORMAL_ROTATE_DIFF_SLOW_START) /
            (FALL2NORMAL_ROTATE_DIFF_SLOW_FULL - FALL2NORMAL_ROTATE_DIFF_SLOW_START),
        0.0f,
        1.0f);

    return 1.0f - slow_progress * (1.0f - FALL2NORMAL_ROTATE_MIN_SCALE);
}

static float fall2normal_rotate_leg_scale(uint8_t side, float diff_scale)
{
    if (fabsf(Planar5Rod[side].phi0) < FALL2NORMAL_ROTATE_UNSCALED_ANGLE) {
        return 1.0f;
    }

    return diff_scale;
}

/* 把 LQR 算出的"轮子应该出多大力矩"转成电机侧指令，
   这里只做换算与限幅，真正下发在 task_control_output.c 的 VEL_Output 里。 */
static void wheel_motor_torque_update(uint8_t wheel_control_suppressed)
{
    if (wheel_control_suppressed) {
        wheel_control_reset();
    } else {
        wheelMotorTorque[LEFT] = pid_update(&WheelTorqueInt[LEFT], wheelTorque[LEFT]);
        wheelMotorTorque[RIGHT] = pid_update(&WheelTorqueInt[RIGHT], wheelTorque[RIGHT]);
    }
}

/* ====================== 动作阶段的"每拍执行器" ======================
 *
 * 分工：状态机在 qm_FSM/directory1/decision.c（代码生成，不要手改）里决定"现在是哪个
 * 动作阶段"，并用一组布尔成员把当前阶段广播出来；本函数负责"这个阶段每一拍要发什么
 * 事件、要不要接管轮/腿/髋的出力"。所以这里只出现"读标志 → 投事件 → 覆盖输出"，
 * 阶段切换本身全部发生在 FSM 里（要改流程得改 .qm 模型再重新生成）。
 *  
 * 用到的成员标志（都由 FSM 的 ENTRY/EXIT 置位/清零）：
 *   jump_approach         Jump_Approach 态：正在接近起跳点，还没起跳
 *   single_stage_desire   single_stage / double_stage_first_prepare：等车头压上台阶
 *   single_stage          single2stand / double_stage_first_recover：已压上，正在翻
 *   climb_step_desire     Climb_Step_Prepare：准备爬台阶，还没开始收腿
 *   climb_step            Climb_to_Stand：正在收腿爬升
 *   second_stage_desire   double_stage_second_prepare：第二级台阶等车头压上去
 *   second_stageing       double_stage_second_recover：第二级正在翻
 *
 * 事件方向：QACTIVE_POST 把信号投进 AO_Class1 的事件队列，FSM 在决策任务下一次派发时
 * 才处理。所以"投了事件"≠"这一拍标志就变了"：从投出到标志翻转之间本函数还会按旧状态
 * 跑若干拍，下面每个分支都必须能安全重复执行（幂等，不依赖"只调用一次"）。
 *
 * 调用顺序依赖（改 system_update() 的调用顺序前先看这里）：
 *   - 本函数在 wheel_motor_torque_update() 之后：所以这里把 wheelMotorTorque 清零才
 *     有效；若挪到它前面，刚清完就被轮控 PID 又写回去了。
 *   - 本函数在 leg_target_update() / hip_workspace_output_update() 之前：hipTorque 与
 *     wheelMotorTorque 会被后面直接消费；而 legForce 只有在 leg_target_update() 跳过
 *     leg_force_update() 时才不被覆盖，它恰好对 single_stage / climb_step /
 *     second_stageing / CTRL_FALL2NORMAL 四种情况跳过（见 1180 行）。
 *   - jump_push / jump_flight 的腿力、腾空时的髋 PD 与轮力矩不在这里写，走的是
 *     leg_force_update() 里的 jump_leg_force_override()（1385 行），因为跳跃阶段仍要
 *     保留腿长跟踪。
 *
 * 本函数会投的信号及对应的状态转移（"→" = FSM 收到后的动作）：
 *   TIM_JUMP_APPROACH_SIG  Jump_Approach → Jump_Push（SetLegLength(HIGH)，随后按
 *                          push_ticks 蹬地）
 *   ROUTE_JUMP_SIG         Jump_Approach → Action_Selector（jump_start=0、
 *                          action_queue_clear()；队列空则再 ACTION_EXIT → Stand）。
 *                          这是"放弃本次（乃至整队）动作"的中止通道。
 *                          注意同一个信号在 Action_Selector 里表示"开始跳跃"，
 *                          在 Jump_Approach 里表示"中止"——语义相反，别读串。
 *   SINGLE_STAGEING_SIG    single_stage / double_stage_first_prepare
 *                          → single2stand / double_stage_first_recover
 *   CLIMBING_SIG           Climb_Step_Prepare → Climb_to_Stand（起 crossover_ticks 定时器）
 *   SECOND_STAGEING_SIG    double_stage_second_prepare → double_stage_second_recover
 * 时间基准：控制周期 1 ms、FreeRTOS tick 1 ms，所以 FSM 里 6 / 40 / 120 tick 的定时器
 * 分别就是 6 ms / 40 ms / 120 ms。
 * ===================================================================== */
static void stage_jump_update(void)
{
    /* ------------------------------------------------------------------
       ① 跳跃"接近段"：判断这一拍能不能起跳
       ------------------------------------------------------------------
       进入条件：FSM 在 Action_Selector 收到 ROUTE_JUMP_SIG 后进入 Jump_Approach 并把
       jump_approach 置 1；同时 action_velocity_target_update()（568 行）已经在用
       profile.approach_speed 接管速度目标往起跳点推——真正的"助跑"在那里，不在这。
       本段只回答一个问题：要不要投 TIM_JUMP_APPROACH_SIG（→ Jump_Push）。

       判据由车速 + 激光测距组成：
         speed_now     LQR 状态里的 VEL（m/s），本车实测速度
         speed_target  profile.approach_speed，设计起跳速度
         speed_max     profile.approach_speed_max，允许起跳的速度上限
         distance_*    激光测距（mm），两路：distance / distance_uart10
       距离三判据（辅助函数见文件开头 156-189 行）：
         distance_ok  落在 (distance_min_mm, distance_max_mm) 开区间内 —— 最优起跳点
         near         距离 ≤ jump_limit_distance_mm —— 已进临界区
         too_near     距离 < distance_min_mm —— 比最优窗口还近
       三个距离判据都是"任一路测距满足即可"（OR），不要求两路一致。
       ------------------------------------------------------------------ */
    if ((pClass->jump_approach != 0U) && (jump_approach_takeover_enabled() != 0U)) {
        const JumpProfile_t *jump_profile = action_get_jump_profile((const Class1 *)pClass);
        const float speed_now = new_modle.x[VEL];
        const float speed_target = action_jump_approach_speed();
        const float speed_max = action_jump_approach_speed_max();
        const float distance_min = (float)jump_profile->distance_min_mm;
        const float distance_max = (float)jump_profile->distance_max_mm;
        const float near_critical_distance = (float)jump_profile->jump_limit_distance_mm;
        /* queue_head == 0 表示当前这发是动作队列里的第一发；连跳的第二发起，
           queue_head 已被 Action_Wait 里的 queue_head++ 推过，不再是 0。 */
        const uint8_t first_jump_in_combo = (pClass->queue_head == 0U) ? 1U : 0U;
        uint8_t distance_ok;
        uint8_t speed_ok;
        uint8_t speed_near_ok;
        uint8_t too_near_abort;

        /* 连跳的后续几发不再重新判距判速，直接推进到 Jump_Push。
           理由：第一发已走完 Action_Wait，车已在起跳窗口附近跑起来，此刻的测距读数和
           第一发进场时完全不同，再按窗口判一次大概率把整队动作卡死或者误中止。
           latch 保证同一次接近只投一个信号，不会每拍都投。 */
        if (first_jump_in_combo == 0U) {
            if (JumpApproachSignalLatched == 0U) {
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, TIM_JUMP_APPROACH_SIG), NULL);
                JumpApproachSignalLatched = 1U;
            }
            return;
        }

        /* distance_min/max 都配 0 表示"这个动作不判距"（原地跳、5 cm 台阶都这么配），
           直接放行；否则查两路测距里是否有落在窗口内的一路。 */
        if ((jump_profile->distance_min_mm == 0U) &&
            (jump_profile->distance_max_mm == 0U)) {
            distance_ok = 1U;
        } else {
            distance_ok = jump_any_distance_in_window(distance_min, distance_max);
        }

        /* speed_ok 单独不足以起跳，只作为下面两个组合判据的输入：
             speed_near_ok ：速度已进 [target, max] 且距离已进临界区 —— 设计意图是
                             "反正来不及减速了，就在临界区里跳"。
             too_near_abort：速度够、但距离比最优窗口还近 —— 这时起跳会直接撞台阶，
                             反而要中止。
           现场注意：目前所有 JumpProfiles 的 jump_limit_distance_mm 都小于
           distance_min_mm（600<670、350<400、350<450），于是"进临界区"必然同时满足
           "太近"，too_near_abort 先命中，下面那个 speed_near_ok 起跳分支实际打不到。
           真要让"临界区内也允许起跳"生效，得把 jump_limit 配到 distance_min 之上。 */
        speed_ok = (speed_now >= speed_target) && (speed_now <= speed_max);
        speed_near_ok = (speed_ok != 0U) &&
                        (near_critical_distance > 0.0f) &&
                        (jump_any_distance_near_or_inside(near_critical_distance) != 0U);
        too_near_abort = (speed_near_ok != 0U) && (jump_any_distance_too_near(distance_min) != 0U);

        /* 三分支互斥，且有优先级：中止 > 起跳 > 超速中止。
           latch 为 1 表示本次接近已经投过信号了，等 FSM 把 jump_approach 清掉再看下一发。 */
        if (JumpApproachSignalLatched == 0U) {
            if (too_near_abort != 0U) {
                /* 太近 + 速度已够 → 放弃。ROUTE_JUMP_SIG 在 Jump_Approach 态里等于"中止"：
                   jump_start=0、action_queue_clear()、回 Action_Selector。 */
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, ROUTE_JUMP_SIG), NULL);
                JumpApproachSignalLatched = 1U;
            } else if ((distance_ok != 0U) || (speed_near_ok != 0U)) {
                /* 正常起跳：距离进窗，或速度够且已进临界区。
                   FSM 收到后 SetLegLength(HIGH) 并进 Jump_Push，蹬地力由
                   jump_leg_force_override() 按 profile.push_leg_force 给。 */
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, TIM_JUMP_APPROACH_SIG), NULL);
                JumpApproachSignalLatched = 1U;
            } else if (speed_now > speed_max) {
                /* 冲过头：速度已超上限，即使距离还没进窗也放弃（再往前就更跳不过去了）。
                   和 too_near_abort 共用同一条中止通道。 */
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, ROUTE_JUMP_SIG), NULL);
                JumpApproachSignalLatched = 1U;
            }
        }
    } else {
        /* 不在接近段（或该 profile 不需要助跑）→ 清 latch，为下一次带助跑的跳跃留干净
           状态。注意：approach_speed == 0 的动作（JUMP_ACT_STEP_5CM / DEBUG）连
           takeover 都不开，它们压根不走上面那段——FSM 进入 Jump_Approach 的 ENTRY 里
           就自己投了 TIM_JUMP_APPROACH_SIG（decision.c:1220-1228），进态即起跳。 */
        JumpApproachSignalLatched = 0U;
    }

    /* ------------------------------------------------------------------
       ② 单级台阶 / 双级台阶的第一级：压上去 → 翻上 → 起身
       ------------------------------------------------------------------
       desire 阶段（FSM 在台阶边待命，车还没压上去）：
         每拍检查车头是否已压到台阶上（pitch < −8°）。满足就投 SINGLE_STAGEING_SIG；
         FSM 转移后 desire 状态被退出、标志自动清 0，所以这个信号等价于"电平判据 +
         靠状态退出实现的一次性 latch"，不会无限重复发。
         注意 PIT 正负号沿用 QEKF 的 Pitch 约定，这里取的是"车头下压"那一侧；
         阈值写死在 −8°，不像 climb 那样走 profile。
       single_stage 阶段（已压上，翻越窗口很短：FSM 侧 6 ms 后就进起身）：
         髋力矩清零 —— 让五连杆"松"下来，靠腿收力把车身拉上去，而不是髋硬顶
         轮力矩清零 —— 防止轮子打滑/反顶，把车身又推回台阶下
         腿力 −80 N  —— 负号 = 往里压（收腿），约定见 planar5rod.c:62
         6 ms 后 FSM 把 ctrl_mode 切成 CTRL_FALL2NORMAL 走标准起身流程：
         单级路径（single2stand → FALL2NORMAL）此时退出本状态、single_stage 清 0；
         双级第一级路径（double_stage_first_recover）原地再等 120 ms 才走，这期间
         本块的覆盖（髋 0 / 轮 0 / 腿 −80）仍然每拍生效——那正是起身想要的固定腿姿。
         这两个数（−8°、−80 N）是硬编码的 magic number，没有 profile 表。
       ------------------------------------------------------------------ */
    if (pClass->single_stage_desire) {
        if (new_modle.x[PIT] < -DEGREE_TO_RAD(8.f)) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, SINGLE_STAGEING_SIG), NULL);
        }
    }
    if (pClass->single_stage) {
        hipTorque[RIGHT] = 0;
        hipTorque[LEFT] = 0;
        wheelMotorTorque[LEFT] = 0.0f;
        wheelMotorTorque[RIGHT] = 0.0f;
        legForce[LEFT] = -80.0f;
        legForce[RIGHT] = -80.0f;
    }

    /* ------------------------------------------------------------------
       ③ 爬台阶（Climb）的"准备段"：等车贴到台阶上，然后放行收腿
       ------------------------------------------------------------------
       本段不改任何出力，只做触发判据 + 计时——因为准备阶段还必须保持正常平衡，
       真正的收腿要等 CLIMBING_SIG 把 FSM 推进 Climb_to_Stand 才由下面 ④ 接管。
       准备态的"贴台阶"动作由别处完成：腿长档位在 FSM 收到 ROUTE_CLIMB_SIG 时已切到
       CLIMB_STEP_PREPARE，前进速度目标由 action_velocity_target_update()（576 行）
       用 profile.crawl_vel 接管（配 0 就是原地不蹭，只等姿态触发）。
       正常触发需要三个条件同时成立：
         1) ClimbDesireTicks ≥ profile.trigger_arm_ticks：进准备态后先等够时间。
            这段"装填时间"是给车贴着台阶往前蹭用的，配 0 就等于立刻可触发。
            上限 0xFFFF 只是防这个计数无限增长（回归 0 会造成误判）。
         2) trigger_raw：车头压到台阶上（pitch < −trigger_pitch_deg），
            或者当前动作就是软限位保护动作（CLIMB_ACT_SOFT_LIMIT）——那条链路
            由摆角/轮轴高度差触发，不走姿态判据，见 docs/soft_limit_climb_guard.md。
         3) 左右腿都要伸到 > 0.28 m：车必须先立起来，蹲着爬不上去。
       软限位动作允许绕过 1) 和 3)，直接 ready（见 docs/soft_limit_climb_guard.md
       的"行为语义"一节）。
       ClimbTriggerReadyPrev 做上升沿检测：只在"从不能触发变成能触发"的那一拍投
       CLIMBING_SIG。少了它，条件成立期间每拍都会投一次，动作队列里会堆一串爬台阶。
       离开准备态时把计时和边沿状态一起清掉，保证下一次爬台阶从头开始计时。
       ------------------------------------------------------------------ */
    if (pClass->climb_step_desire) {
        const ClimbProfile_t *climb_profile = action_get_climb_profile((const Class1 *)pClass);
        uint8_t soft_limit_climb_active;
        uint8_t trigger_raw;
        uint8_t trigger_ready;

        if (ClimbDesireTicks < 0xFFFFU) {
            ++ClimbDesireTicks;
        }

        soft_limit_climb_active = soft_limit_climb_current_action();
        /* 姿态判据是"低头到阈值以下"：pitch 取负方向，和 climb profile 里
           trigger_pitch_deg 填正数（5.5 / 6.0）配合使用。 */
        trigger_raw =
            ((new_modle.x[PIT] < -DEGREE_TO_RAD(climb_profile->trigger_pitch_deg)) ||
             (soft_limit_climb_active != 0U)) ? 1U : 0U;
        if (soft_limit_climb_active != 0U) {
            trigger_ready = 1U;
        } else {
            trigger_ready = ((ClimbDesireTicks >= climb_profile->trigger_arm_ticks) &&
                             (trigger_raw != 0U)&&(Planar5Rod[LEFT].L0 > 0.28f)&&Planar5Rod[RIGHT].L0 > 0.28f) ? 1U : 0U;
        }

        if ((trigger_ready != 0U) && (ClimbTriggerReadyPrev == 0U)) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, CLIMBING_SIG), NULL);
        }

        ClimbTriggerReadyPrev = trigger_ready;
    } else {
        ClimbDesireTicks = 0U;
        ClimbTriggerReadyPrev = 0U;
    }

    /* ------------------------------------------------------------------
       ④ 爬台阶的"收腿爬升段"：CLIMBING_SIG 转移进来后的出力
       ------------------------------------------------------------------
       FSM 侧同时用 profile.crossover_ticks 起了定时器，时间一到就把 ctrl_mode 切成
       CTRL_FALL2NORMAL 去走标准起身流程，所以这一段是限时的。
       这一段的出力完全按 profile 走，不依赖 LQR：
         髋力矩 = climb_hip_torque（当前机型表里全配 0，即不主动抬髋）
         轮力矩 = 0（爬台阶靠收腿把车拉上去，不靠轮子蹬）
         腿力   = climb_leg_force（当前全配 −80 N，即收腿）
       软限位保护动作（CLIMB_ACT_SOFT_LIMIT）是唯一例外：触发时的腿姿不可预测，
       固定力矩顶不动，所以改用摆角闭环把 phi0 往 −30° 拉，见
       soft_limit_climb_step_hip_torque()（Kp/Kd/限幅是文件顶部常量）。
       注意：SOFT_LIMIT_CLIMB_ENABLE = 0U，软限位当前整体关闭，
       SoftLimitClimbLatched 恒为 0 → soft_limit_climb_current_action() 恒返回 0，
       所以上面那个 if 分支现在进不去，实际一直走固定力矩。以后打开开关要连同
       docs/soft_limit_climb_guard.md 一起复核（文档写目标 30°，常量是 −30°）。
       ------------------------------------------------------------------ */
    if (pClass->climb_step) {
        const ClimbProfile_t *climb_profile = action_get_climb_profile((const Class1 *)pClass);

        if (soft_limit_climb_current_action() != 0U) {
            hipTorque[LEFT] = soft_limit_climb_step_hip_torque(LEFT, climb_profile);
            hipTorque[RIGHT] = soft_limit_climb_step_hip_torque(RIGHT, climb_profile);
        } else {
            hipTorque[RIGHT] = climb_profile->climb_hip_torque;
            hipTorque[LEFT] = climb_profile->climb_hip_torque;
        }
        wheelMotorTorque[LEFT] = 0.0f;
        wheelMotorTorque[RIGHT] = 0.0f;
        legForce[LEFT] = climb_profile->climb_leg_force;
        legForce[RIGHT] = climb_profile->climb_leg_force;
    }

    /* ------------------------------------------------------------------
       ⑤ 双级台阶的第二级：结构和 ② 完全一样，只差收腿力
       ------------------------------------------------------------------
       desire → 压到台阶（pitch < −8°）→ SECOND_STAGEING_SIG →
       double_stage_second_recover（second_stageing=1）；FSM 侧同样 6 ms 后切
       CTRL_FALL2NORMAL 起身，退出该状态时 second_stageing 自动清 0。
       腿力取 −150 N（比第一级的 −80 N 更狠）：第二级台阶更高、车身更斜，需要更大的
       收腿力才拉得上去。这个数同样是硬编码 magic number，调参时注意第一级/第二级
       两处（−80 / −150）是各写各的，没有共用 profile。
       ------------------------------------------------------------------ */
    if (pClass->second_stage_desire) {
        if (new_modle.x[PIT] < -DEGREE_TO_RAD(8.f)) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, SECOND_STAGEING_SIG), NULL);
        }
    }
    if (pClass->second_stageing) {
        hipTorque[RIGHT] = 0;
        hipTorque[LEFT] = 0;
        wheelMotorTorque[LEFT] = 0.0f;
        wheelMotorTorque[RIGHT] = 0.0f;
        legForce[LEFT] = -150.0f;
        legForce[RIGHT] = -150.0f;
    }
}

static void soft_limit_climb_guard_update(void)
{
    float left_abs = soft_limit_climb_world_swing_abs(LEFT);
    float right_abs = soft_limit_climb_world_swing_abs(RIGHT);
    float support_height_diff = soft_limit_climb_support_height_diff();
    uint8_t trigger_side = soft_limit_climb_swing_side(left_abs, right_abs);

    SoftLimitClimbSwingAbs[LEFT] = left_abs;
    SoftLimitClimbSwingAbs[RIGHT] = right_abs;
    SoftLimitClimbTriggerRad = SOFT_LIMIT_CLIMB_TRIGGER_RAD;
    SoftLimitClimbSupportHeightDiffM = support_height_diff;
    SoftLimitClimbSupportHeightThresholdM = SOFT_LIMIT_CLIMB_SUPPORT_HEIGHT_DIFF_M;

    if (SOFT_LIMIT_CLIMB_ENABLE == 0U) {
        SoftLimitClimbConfirmTicks = 0U;
        SoftLimitClimbLatched = 0U;
        SoftLimitClimbTriggerSide = 0U;
        return;
    }

    if (SoftLimitClimbCooldownTicks > 0U) {
        --SoftLimitClimbCooldownTicks;
    }

    if (SoftLimitClimbLatched != 0U) {
        if ((SoftLimitClimbCooldownTicks == 0U) &&
            (soft_limit_climb_action_active() == 0U) &&
            (left_abs < SOFT_LIMIT_CLIMB_RELEASE_RAD) &&
            (right_abs < SOFT_LIMIT_CLIMB_RELEASE_RAD)) {
            SoftLimitClimbLatched = 0U;
            SoftLimitClimbTriggerSide = 0U;
        }
        return;
    }

    if (trigger_side == 0U ||
        support_height_diff < SOFT_LIMIT_CLIMB_SUPPORT_HEIGHT_DIFF_M ||
        soft_limit_climb_can_start() == 0U) {
        SoftLimitClimbConfirmTicks = 0U;
        return;
    }

    if (SoftLimitClimbConfirmTicks < SOFT_LIMIT_CLIMB_CONFIRM_TICKS) {
        ++SoftLimitClimbConfirmTicks;
    }
    if (SoftLimitClimbConfirmTicks < SOFT_LIMIT_CLIMB_CONFIRM_TICKS) {
        return;
    }

    if (action_queue_start_single(ROUTE_CLIMB, SOFT_LIMIT_CLIMB_ACTION_ID) != 0U) {
        SoftLimitClimbLatched = 1U;
        SoftLimitClimbTriggerSide = trigger_side;
        SoftLimitClimbCooldownTicks = SOFT_LIMIT_CLIMB_COOLDOWN_TICKS;
        SoftLimitClimbConfirmTicks = 0U;
        ++SoftLimitClimbTriggerCount;
    }
}

static uint8_t soft_limit_climb_can_start(void)
{
    if (pClass == NULL) {
        return 0U;
    }

    if (pClass->fly != 0U ||
        pClass->ctrl_mode == CTRL_FALL ||
        pClass->ctrl_mode == CTRL_NORMAL2FALL ||
        pClass->ctrl_mode == CTRL_FALL2NORMAL) {
        return 0U;
    }

    return (soft_limit_climb_action_active() == 0U) ? 1U : 0U;
}

static uint8_t soft_limit_climb_action_active(void)
{
    if (pClass == NULL) {
        return 0U;
    }

    return (uint8_t)((pClass->action_start != 0U) ||
                     (pClass->jump_approach != 0U) ||
                     (pClass->jump_push != 0U) ||
                     (pClass->jump_flight != 0U) ||
                     (pClass->jump_land != 0U) ||
                     (pClass->jump1_another != 0U) ||
                     (pClass->jump2_another != 0U) ||
                     (pClass->single_stage_desire != 0U) ||
                     (pClass->single_stage != 0U) ||
                     (pClass->climb_step_desire != 0U) ||
                     (pClass->climb_step != 0U) ||
                     (pClass->second_stage_desire != 0U) ||
                     (pClass->second_stageing != 0U));
}

static float soft_limit_climb_world_swing_abs(uint8_t side)
{
    return fabsf(angle_limit(Planar5Rod[side].phi0 - estimateData.imu.pitch,
                             -PI,
                             PI));
}

static float soft_limit_climb_support_height_diff(void)
{
    return fabsf(Planar5Rod[LEFT].Wheel_axis[y_axis] -
                 Planar5Rod[RIGHT].Wheel_axis[y_axis]);
}

static uint8_t soft_limit_climb_swing_side(float left_abs, float right_abs)
{
    uint8_t left_trigger = (left_abs > SOFT_LIMIT_CLIMB_TRIGGER_RAD) ? 1U : 0U;
    uint8_t right_trigger = (right_abs > SOFT_LIMIT_CLIMB_TRIGGER_RAD) ? 1U : 0U;

    if (left_trigger != 0U && right_trigger != 0U) {
        return 3U;
    }
    if (left_trigger != 0U) {
        return 1U;
    }
    if (right_trigger != 0U) {
        return 2U;
    }
    return 0U;
}

/* 决定这一拍两条腿各要多长：
   档位目标（system_d.leg_length_d[mode]）→ roll 补偿（左右可不同）→ 软限位 → 动作覆盖。
   输出写进 leg_ltd[LEFT/RIGHT]，后面 leg_force_update 会把它变成推力。 */
static void leg_target_update(void)
{
    float leg_length = system_d.leg_length_d[system_d.leg_length_mode];
    float left_length = 0.0f;
    float right_length = 0.0f;
    float left_th_target = JUMP_LEG_SWING_TARGET_ANGLE;
    float right_th_target = JUMP_LEG_SWING_TARGET_ANGLE;

    if (pClass->ctrl_mode != CTRL_FALL2NORMAL &&
        !pClass->single_stage &&
        !pClass->climb_step &&
        !pClass->second_stageing) {
        leg_force_update(leg_length);
        if (!pClass->jump_push && !pClass->jump_flight) {
            left_length = leg_ltd[LEFT].x1;
            right_length = leg_ltd[RIGHT].x1;
            left_th_target = leg_projection_th_target(left_length);
            right_th_target = leg_projection_th_target(right_length);
            leg_projection_roll_bias_apply(left_length, right_length,
                                           &left_th_target, &right_th_target);
        }
        system_d.lqr_xd[TH0] = left_th_target;
        system_d.lqr_xd[TH1] = right_th_target;
    }

    system_d.lqr_xd[PIT] = pitch_expected_angle_limit(0.0f);
}

static float pitch_expected_angle_limit(float target)
{
    float chassis_speed = fabsf(new_modle.x[VEL]);
    float half_range = PITCH_EXPECT_LIMIT_K * chassis_speed + PITCH_EXPECT_LIMIT_B;
    float theta_b = new_modle.x[PIT];

    if (half_range < 0.0f) {
        half_range = 0.0f;
    }

    return float_constrain(target, theta_b - half_range, theta_b + half_range);
}

/* 由当前腿长反算"摆角目标"，让脚在地面的前后投影固定在标定点上（见 docs/leg_projection_angle_target.md）。
   为什么不用查表：查表是"每个档位一个角度"，但 roll 补偿会让左右腿长不同，
   同一个角度会让脚的位置前后漂，车就会持续往前跑。 */
static float leg_projection_th_target(float leg_length)
{
    float mid_length = system_d.leg_length_d[MID];
    float support_x = mid_length * arm_sin_f32(th0offset_);
    float limited_length = float_constrain(leg_length, LEGLENGTH_MIN, LEGLENGTH_MAX);
    float sin_theta = float_constrain(support_x / limited_length, -0.95f, 0.95f);

    return asinf(sin_theta);
}

static void leg_projection_roll_bias_apply(float left_length, float right_length,
                                           float *left_target, float *right_target)
{
    float length_diff;

    if (left_target == NULL || right_target == NULL) {
        return;
    }

    length_diff = fabsf(left_length - right_length);
    if (length_diff > LEG_PROJECTION_ROLL_BIAS_LENGTH_DIFF_M) {
        *left_target += LEG_PROJECTION_ROLL_BIAS_RAD;
        *right_target += LEG_PROJECTION_ROLL_BIAS_RAD;
    }
}

/* 把"腿力 + 髋力矩"经五连杆雅可比换算成 4 个髋电机力矩，并叠加气弹簧附加力矩。
   这是控制链最后一步几何换算，换算表（J）由 planar5rod.c 每拍更新。 */
static void hip_workspace_output_update(void)
{
    if (RobotProfile_IsSentry()) {
        pfr_update(&Planar5Rod[LEFT], legForce[LEFT], hipTorque[LEFT], &hipMotorTorque[LB], &hipMotorTorque[LF]);
        pfr_update(&Planar5Rod[RIGHT], legForce[RIGHT], hipTorque[RIGHT], &hipMotorTorque[RB], &hipMotorTorque[RF]);
        if (!pClass->jump1_another &&
            !pClass->jump2_another &&
            !pClass->jump_push &&
            !pClass->jump_flight &&
            !pClass->jump_land) {
            hipMotorTorque[LB] += Planar5Rod[LEFT].torque_offset[0];
            hipMotorTorque[LF] += Planar5Rod[LEFT].torque_offset[1];
            hipMotorTorque[RB] += Planar5Rod[RIGHT].torque_offset[0];
            hipMotorTorque[RF] += Planar5Rod[RIGHT].torque_offset[1];
        }
    } else {
        pfr_update(&Planar5Rod[LEFT], legForce[LEFT], hipTorque[LEFT], &hipMotorTorque[LF], &hipMotorTorque[LB]);
        pfr_update(&Planar5Rod[RIGHT], legForce[RIGHT], hipTorque[RIGHT], &hipMotorTorque[RF], &hipMotorTorque[RB]);
        if (!pClass->jump1_another &&
            !pClass->jump2_another &&
            !pClass->jump_push &&
            !pClass->jump_flight &&
            !pClass->jump_land) {
            hipMotorTorque[LB] += Planar5Rod[LEFT].torque_offset[1];
            hipMotorTorque[LF] += Planar5Rod[LEFT].torque_offset[0];
            hipMotorTorque[RB] += Planar5Rod[RIGHT].torque_offset[1];
            hipMotorTorque[RF] += Planar5Rod[RIGHT].torque_offset[0];
        }
    }
}


/* 腿力计算入口：对左右腿各算一次"这条腿要出多大力(N)"，结果放 legForce[]。
   力 = 腿长 PD + 体重支撑 + roll 补偿 + 气弹簧前馈 + 加速度补偿（具体在 leg_force_calculate 里）。 */
static void leg_force_update(float leg_length)
{
    leg_roll_comp_t roll_comp = leg_roll_comp_build(leg_length);

    LTDUpdate(&leg_ltd[LEFT], roll_comp.left_target);
    LTDUpdate(&leg_ltd[RIGHT], roll_comp.right_target);

    for (uint8_t side = LEFT; side <= RIGHT; ++side) {
        legForce[side] = leg_force_calculate(side, &roll_comp);
    }

    jump_leg_force_override(roll_comp.force_dev);
}

/* 单条腿的推力计算（纯计算，无副作用）：
     PD   ：腿长跟踪（LTD 给平滑目标，PD 出力）
     体重 ：抵消自重，让车"站得住"
     roll ：左右高度不同（斜坡/单腿踩台阶）时补一个力差
     弹簧 ：气弹簧本身出力，要前馈掉，否则 PD 一直在和弹簧较劲
     加速度：上下颠簸时补 (g − a_z) 那一项，减轻"落地砸"的感觉 */
static float leg_force_calculate(uint8_t side, const leg_roll_comp_t *roll_comp)
{
    float side_sign = (side == LEFT) ? 1.0f : -1.0f;
    float leg_length_error = leg_ltd[side].x1 - Planar5Rod[side].L0;

    return leg_body_support_force(side) +
           leg_length_pd_update(&LegCtrl[side], leg_length_error) +
           side_sign * roll_comp->force_dev +
           Spring_Gamma * (leg_ltd[side].x2 - Planar5Rod[side].L0_v) +
           25.0f * (9.8f - filiter_accel);
}

static float leg_length_pd_update(pid_t *pid, float error)
{
    pid->last_error = pid->cur_error;
    pid->cur_error = error;
    pid->sum_error = 0.0f;
    pid->output = pid->kp * pid->cur_error +
                  pid->kd * (pid->cur_error - pid->last_error);

    return pid->output = Limiter(pid->output, pid->output_max);
}

static const float TERRAIN_ROLL_TRACK_WIDTH = 0.40f;
static const float TERRAIN_ROLL_HALF_TRACK = 0.20f;
static const float TERRAIN_ROLL_LIMIT = DEGREE_TO_RAD(25.0f);

static leg_roll_comp_t leg_roll_comp_build(float leg_length)
{
    uint8_t roll_enabled = (pClass->ctrl_mode != CTRL_FALL2NORMAL);
    uint8_t terrain_enabled = (roll_enabled != 0U) && (leg_roll_terrain_is_disabled() == 0U);
    float terrain_roll = terrain_enabled ? TerrainRollHat : 0.0f;
    float terrain_roll_tan = tanf(terrain_roll);
    float accel_comp = 0.003f * (9.8f - filiter_accel);
    leg_roll_comp_t comp;

    comp.force_dev = roll_enabled ? Roll_AngleCtrl.output : 0.0f;
    comp.left_target = leg_length + TERRAIN_ROLL_HALF_TRACK * terrain_roll_tan + accel_comp;
    comp.right_target = leg_length - TERRAIN_ROLL_HALF_TRACK * terrain_roll_tan + accel_comp;
    leg_roll_targets_limit(&comp.left_target, &comp.right_target);

    return comp;
}

static uint8_t leg_roll_terrain_is_disabled(void)
{
    return (uint8_t)((pClass->chassis_mode == CHASSIS_ROTATE) ||
                     (fabsf(estimateData.imu.yaw_w) > TERRAIN_ROLL_YAW_RATE_DISABLE_TH));
}

static void leg_roll_targets_limit(float *left_target, float *right_target)
{
    float left_overflow = 0.0f;
    float right_overflow = 0.0f;

    if (*left_target > LEGLENGTH_MAX) {
        left_overflow = *left_target - LEGLENGTH_MAX;
        *left_target = LEGLENGTH_MAX;
    } else if (*left_target < LEGLENGTH_MIN) {
        left_overflow = *left_target - LEGLENGTH_MIN;
        *left_target = LEGLENGTH_MIN;
    }

    if (*right_target > LEGLENGTH_MAX) {
        right_overflow = *right_target - LEGLENGTH_MAX;
        *right_target = LEGLENGTH_MAX;
    } else if (*right_target < LEGLENGTH_MIN) {
        right_overflow = *right_target - LEGLENGTH_MIN;
        *right_target = LEGLENGTH_MIN;
    }

    *left_target -= right_overflow;
    *right_target -= left_overflow;

    *left_target = float_constrain(*left_target, LEGLENGTH_MIN, LEGLENGTH_MAX);
    *right_target = float_constrain(*right_target, LEGLENGTH_MIN, LEGLENGTH_MAX);
}

static float leg_body_support_force(uint8_t side)
{
    uint8_t roll_enabled = (pClass->ctrl_mode != CTRL_FALL2NORMAL);
    float theta = (side == LEFT) ? new_modle.x[TH0] : new_modle.x[TH1];

    return BODY_WEIGHT * arm_cos_f32(theta) / 2.0f *
           (!pClass->fly) * roll_enabled;
}

static void jump_leg_force_override(float roll_force_dev)
{
    const JumpProfile_t *jump_profile = action_get_jump_profile((const Class1 *)pClass);

    if (pClass->jump_push) {
        legForce[LEFT] = jump_profile->push_leg_force + roll_force_dev;
        legForce[RIGHT] = jump_profile->push_leg_force - roll_force_dev;
    } else if (pClass->jump_flight) {
        legForce[LEFT] = jump_profile->flight_leg_force;
        legForce[RIGHT] = jump_profile->flight_leg_force;
        wheelMotorTorque[LEFT] = 0.0f;
        wheelMotorTorque[RIGHT] = 0.0f;
        hipTorque[LEFT] = Limiter(jump_profile->flight_hip_kp * angle_limit(JUMP_LEG_SWING_TARGET_ANGLE - new_modle.x[TH0], -PI, PI) +
                                      jump_profile->flight_hip_kd * (0 - new_modle.x[DTH0]),
                                  jump_profile->flight_hip_limit);
        hipTorque[RIGHT] = Limiter(jump_profile->flight_hip_kp * angle_limit(JUMP_LEG_SWING_TARGET_ANGLE - new_modle.x[TH1], -PI, PI) +
                                       jump_profile->flight_hip_kd * (0 - new_modle.x[DTH1]),
                                   jump_profile->flight_hip_limit);
    } else if (pClass->jump1_another) {
        legForce[LEFT] = 350 + roll_force_dev;
        legForce[RIGHT] = 350 - roll_force_dev;
        if ((Planar5Rod[LEFT].L0 + Planar5Rod[RIGHT].L0) / 2.0f > 0.33f) {
            QTimeEvt_disarm(&Class1_inst.timeEvt_Jump_1);
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, TIM_JUMP_1_SIG), NULL);
        }
    } else if (pClass->jump2_another) {
        legForce[LEFT] = -850.0f;
        legForce[RIGHT] = -850.0f;
        wheelMotorTorque[LEFT] = 0.0f;
        wheelMotorTorque[RIGHT] = 0.0f;
        hipTorque[LEFT] = Limiter(5.0f * angle_limit(0.f - new_modle.x[TH0], -PI, PI) + 1.0f * (0 - new_modle.x[DTH0]), 5);
        hipTorque[RIGHT] = Limiter(5.0f * angle_limit(0.f - new_modle.x[TH1], -PI, PI) + 1.0f * (0 - new_modle.x[DTH1]), 5);
    }
}

static void terrain_roll_update(void)
{
    float z_left = Planar5Rod[LEFT].Wheel_axis[y_axis];
    float z_right = Planar5Rod[RIGHT].Wheel_axis[y_axis];
    
    // 计算左右轮轴在车体坐标系下的高度差对应的“相对坡度”
    float support_roll_rel = atan2f(z_left - z_right, TERRAIN_ROLL_TRACK_WIDTH);

    // 将支撑面相对底盘的坡度与底盘 IMU 绝对 Roll 叠加，得到真实地面的“绝对坡度”
    float terrain_roll_meas = support_roll_rel + DEGREE_TO_RAD(estimateData.imu.roll);

    TerrainRollMeas = Limiter(terrain_roll_meas, TERRAIN_ROLL_LIMIT);
    if (pClass->fly ||
        pClass->ctrl_mode == CTRL_FALL ||
        pClass->ctrl_mode == CTRL_NORMAL2FALL ||
        pClass->ctrl_mode == CTRL_FALL2NORMAL) {
        return;
    }

    if (leg_roll_terrain_is_disabled() != 0U) {
        TerrainRollHat *= TERRAIN_ROLL_TURN_DECAY;
        if (fabsf(TerrainRollHat) < 1e-4f) {
            TerrainRollHat = 0.0f;
        }
        return;
    }

    TerrainRollHat = TerrainRollMeas;
}

static const float NAV_FLYSLOPE_PEAK_TH = 0.292f;
static const float NAV_FLYSLOPE_CONTACT_TH = 0.265f;
static const float NAV_FLYSLOPE_DROP_MIN = 0.020f;
static const TickType_t NAV_FLYSLOPE_TIMEOUT_RTOS_TICK = pdMS_TO_TICKS(5000U);

void navigation_flyslope_update(void)
{
    uint8_t navigation_cmd = UnifiedMode_GetNavigationChassisCmd();
    float leg_length_real = (Planar5Rod[LEFT].L0 + Planar5Rod[RIGHT].L0) / 2.0f;

    if ((!NavigationFlySlopeActive) &&
        (navigation_cmd == NAVIGATION_CHASSISCMD_FLY_SLOPE)) {
        navigation_flyslope_start(leg_length_real);
    }

    if (NavigationFlySlopeActive != 0U) {
        if (leg_length_real > NavigationFlySlopeLegPeak) {
            NavigationFlySlopeLegPeak = leg_length_real;
        }

        if (NavigationFlySlopeLegPeak >= NAV_FLYSLOPE_PEAK_TH) {
            NavigationFlySlopePeakReached = 1U;
        }

        if (NavigationFlySlopePeakReached &&
            (leg_length_real <= NAV_FLYSLOPE_CONTACT_TH) &&
            ((NavigationFlySlopeLegPeak - leg_length_real) >= NAV_FLYSLOPE_DROP_MIN)) {
            SetLegLength(MID);
            navigation_flyslope_reset_state();
        }

        if ((xTaskGetTickCount() - NavigationFlySlopeStartTick) >= NAV_FLYSLOPE_TIMEOUT_RTOS_TICK) {
            SetLegLength(MID);
            navigation_flyslope_reset_state();
        }
    }

    if (navigation_cmd != NAVIGATION_CHASSISCMD_FLY_SLOPE) {
        if ((NavigationFlySlopeActive != 0U) &&
            (NavigationFlySlopePeakReached == 0U) &&
            (leg_length_real <= system_d.leg_length_d[MID])) {
            navigation_flyslope_reset_state();
        }
    }
}

void navigation_flyslope_request(void)
{
    float leg_length_real = (Planar5Rod[LEFT].L0 + Planar5Rod[RIGHT].L0) / 2.0f;

    navigation_flyslope_start(leg_length_real);
}

static void navigation_flyslope_start(float leg_length_real)
{
    if (NavigationFlySlopeActive != 0U) {
        return;
    }

    NavigationFlySlopeActive = 1U;
    NavigationFlySlopePeakReached = 0U;
    NavigationFlySlopeStartTick = xTaskGetTickCount();
    NavigationFlySlopeLegPeak = leg_length_real;
    SetLegLength(FLY);
}

static void navigation_flyslope_reset_state(void)
{
    NavigationFlySlopeActive = 0U;
    NavigationFlySlopePeakReached = 0U;
    NavigationFlySlopeStartTick = 0U;
    NavigationFlySlopeLegPeak = 0.0f;
}

static void wheel_pid_reset(pid_t *pid)
{
    pid->cur_error = 0.0f;
    pid->last_error = 0.0f;
    pid->sum_error = 0.0f;
    pid->output = 0.0f;
}

static uint8_t soft_limit_climb_current_action(void)
{
    if (pClass == NULL) {
        return 0U;
    }

    return (uint8_t)((SoftLimitClimbLatched != 0U) &&
                     (pClass->action_cmd.route == (uint8_t)ROUTE_CLIMB) &&
                     (pClass->action_cmd.action_id == (uint8_t)SOFT_LIMIT_CLIMB_ACTION_ID));
}

static float soft_limit_climb_step_hip_torque(uint8_t side, const ClimbProfile_t *climb_profile)
{
    float swing_angle = angle_limit(Planar5Rod[side].phi0, -PI, PI);
    float swing_rate = Planar5Rod[side].phi0_w;
    float base_torque = (climb_profile != NULL) ? climb_profile->climb_hip_torque : 0.0f;
    float swing_error = angle_limit(swing_angle - SOFT_LIMIT_CLIMB_SWING_TARGET_RAD, -PI, PI);
    float correction = CLIMB_HIP_SWING_KP * swing_error -
                       CLIMB_HIP_SWING_KD * swing_rate;

    return Limiter(base_torque + correction, CLIMB_HIP_SWING_LIMIT);
}

static void wheel_control_reset(void)
{
    wheelTorque[LEFT] = 0.0f;
    wheelTorque[RIGHT] = 0.0f;
    wheelMotorTorque[LEFT] = 0.0f;
    wheelMotorTorque[RIGHT] = 0.0f;
    WheelCmdApplied[LEFT] = 0.0f;
    WheelCmdApplied[RIGHT] = 0.0f;
    new_modle.u[0] = 0.0f;
    new_modle.u[1] = 0.0f;
    wheel_pid_reset(&WheelTorqueInt[LEFT]);
    wheel_pid_reset(&WheelTorqueInt[RIGHT]);
}

static uint8_t action_wait_active(void)
{
    if (pClass->action_start == 0U) {
        return 0U;
    }

    if (pClass->jump_push || pClass->jump_flight || pClass->jump_land) {
        return 0U;
    }

    if (pClass->climb_step_desire || pClass->climb_step) {
        return 0U;
    }

    if (pClass->second_stage_desire || pClass->second_stageing) {
        return 0U;
    }

    return 1U;
}

static uint8_t action_wait_takeover_enabled(void)
{
    if (pClass->action_cmd.route == ROUTE_JUMP &&
        pClass->action_cmd.action_id < (uint8_t)JUMP_ACT_MAX) {
        return JumpProfiles[pClass->action_cmd.action_id].action_wait_ticks > 0U;
    }

    if (pClass->action_cmd.route == ROUTE_CLIMB &&
        pClass->action_cmd.action_id < (uint8_t)CLIMB_ACT_MAX) {
        return ClimbProfiles[pClass->action_cmd.action_id].action_wait_ticks > 0U;
    }

    return 0U;
}

static float action_wait_target_speed(void)
{
    if (pClass->action_cmd.route == ROUTE_JUMP &&
        pClass->action_cmd.action_id < (uint8_t)JUMP_ACT_MAX) {
        return JumpProfiles[pClass->action_cmd.action_id].action_wait_speed;
    }

    if (pClass->action_cmd.route == ROUTE_CLIMB &&
        pClass->action_cmd.action_id < (uint8_t)CLIMB_ACT_MAX) {
        return ClimbProfiles[pClass->action_cmd.action_id].action_wait_speed;
    }

    return 0.0f;
}

static float action_jump_approach_speed(void)
{
    if (pClass->action_cmd.route == ROUTE_JUMP &&
        pClass->action_cmd.action_id < (uint8_t)JUMP_ACT_MAX) {
        return JumpProfiles[pClass->action_cmd.action_id].approach_speed;
    }

    return JumpProfiles[JUMP_ACT_DEBUG].approach_speed;
}

static float action_jump_approach_speed_max(void)
{
    float speed_max = JumpProfiles[JUMP_ACT_DEBUG].approach_speed_max;

    if (pClass->action_cmd.route == ROUTE_JUMP &&
        pClass->action_cmd.action_id < (uint8_t)JUMP_ACT_MAX) {
        speed_max = JumpProfiles[pClass->action_cmd.action_id].approach_speed_max;
    }

    if (speed_max < action_jump_approach_speed()) {
        speed_max = action_jump_approach_speed();
    }

    return speed_max;
}

static uint8_t jump_approach_takeover_enabled(void)
{
    if (pClass->action_cmd.route != ROUTE_JUMP) {
        return 0U;
    }

    if (pClass->action_cmd.action_id >= (uint8_t)JUMP_ACT_MAX) {
        return 0U;
    }

    return (JumpProfiles[pClass->action_cmd.action_id].approach_speed > 0.0f) ? 1U : 0U;
}

static float action_climb_seek_speed(void)
{
    if (pClass->action_cmd.route == ROUTE_CLIMB &&
        pClass->action_cmd.action_id < (uint8_t)CLIMB_ACT_MAX) {
        return ClimbProfiles[pClass->action_cmd.action_id].crawl_vel;
    }

    return ClimbProfiles[CLIMB_ACT_DEBUG].crawl_vel;
}
