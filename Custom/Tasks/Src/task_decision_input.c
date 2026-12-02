/*
 * @file  task_decision_input.c
 * @brief 把"人的意图"变成"车的目标"：速度、转向、腿长、跟随、小陀螺。
 *
 * 输入来自遥控器摇杆/拨杆/拨轮（步兵），或键鼠 + 导航（PC/哨兵）。
 * 输出统一写进 system_d（lqr_xd、leg_length_mode 等），控制层只认 system_d。
 *
 * 这里最容易被低估的是"按功率限速"那部分：功率紧张时不能简单砍速度，
 * 否则车会一顿一顿；所以有加速限幅、减速限幅、小陀螺查表限速三套东西，
 * 且都受 POWER_CONTROL_ENABLE 开关控制（当前 config.h 里是 0，即不启用）。
 *
 * 文件结构（按顺序读比较顺）：
 *   ① 常量区：小陀螺转角速度上限、退出保持时间、45° 斜移系数、按功率限速的门限
 *   ② RC_Lost_handler / 跟随（follow_*）：云台跟随相关的目标生成
 *   ③ Class1_handler：每拍主入口，按模式分派到不同目标生成逻辑
 *   ④ 辅助：速度限幅、小陀螺限速查表、输入滤波
 */
#include "task_decision_internal.h"
#include "can_driver.h"

extern float distance;
extern float distance_uart10;
extern float yaw_mec_angle_offset[4];

/* ---- 小陀螺与移动的手感常数 ----
   ROTATE_DYAW_RATE_LIMIT        进入小陀螺时转向角速度斜坡上限(rad/s²)，防甩头
   ROTATE_EXIT_DYAW_RATE_LIMIT   退出时更温和一点
   ROTATE_EXIT_LINEAR_YAW_GATE   退出时如果车头偏差超过 10° 就先摆正
   ROTATE_EXIT_FRONT_HOLD_TICKS  退出后保持前向 500 ms，避免连招时来回甩
   AVOID_DIAGONAL_SPEED_SCALE    45° 斜移时把速度乘 √2，保证分量速度不变
   AVOID_DIAGONAL_YAW_OFFSET_DEG 斜移时同时偏 45° 的朝向
   SPIN_SENTRY_SPEED_SCALE       哨兵小陀螺再降速到 80% */
static const float ROTATE_DYAW_RATE_LIMIT = 2.5f;
static const float ROTATE_EXIT_DYAW_RATE_LIMIT = 2.0f;
static const float ROTATE_EXIT_LINEAR_YAW_GATE_DEG = 10.0f;
static const TickType_t ROTATE_EXIT_FRONT_HOLD_TICKS = pdMS_TO_TICKS(500U);
static const float AVOID_DIAGONAL_SPEED_SCALE = 1.41421356f;
static const float AVOID_DIAGONAL_YAW_OFFSET_DEG = 45.0f;
static const float SPIN_SENTRY_SPEED_SCALE = 0.8f;

/* ---- 按功率限速的门限 ----
   VELOCITY_ERROR_LIMIT_POWER_LOW/HIGH_W  功率越低，允许的速度误差窗口越小（80 W → 160 W 线性放开）
   VELOCITY_ACCEL/DECEL_LIMIT_MIN/MAX_MPS 加速度/减速度限幅的上下界（功率紧张时收窄）
   VELOCITY_DECEL_DEADBAND_MPS            速度差小于这个值就不算"要减速"，避免抖动
   RC_LOST_BUZZER_COOLDOWN_TICKS          遥控丢失蜂鸣的最短间隔 2 s，防止刷屏 */
#define VELOCITY_ERROR_LIMIT_POWER_LOW_W (80.0f)
#define VELOCITY_ERROR_LIMIT_POWER_HIGH_W (160.0f)
#define VELOCITY_ACCEL_LIMIT_MIN_MPS (0.36f)
#define VELOCITY_ACCEL_LIMIT_MAX_MPS (0.72f)
#define VELOCITY_DECEL_LIMIT_MIN_MPS (0.72f)
#define VELOCITY_DECEL_LIMIT_MAX_MPS (1.44f)
#define VELOCITY_DECEL_DEADBAND_MPS (0.05f)
#define RC_LOST_BUZZER_COOLDOWN_TICKS pdMS_TO_TICKS(2000U)

#if POWER_CONTROL_ENABLE
typedef struct {
    uint16_t upper_power_w;
    float speed_radps;
} SpinSpeedLimitEntry_t;

static const SpinSpeedLimitEntry_t SPIN_SPEED_LIMIT_TABLE[] = {
    { 50U, 10.5f },
    { 55U, 12.0f },
    { 60U, 12.6f },
    { 65U, 13.5f },
    { 70U, 14.4f },
    { 75U, 15.6f },
    { 80U, 16.5f },
    { 85U, 18.0f },
    { 90U, 18.81f },
    { 95U, 19.5f },
};

static const float SPIN_SPEED_LIMIT_MAX_RADPS = 20.25f;
static const float SPIN_SPEED_LIMIT_HARD_MAX_RADPS = 13.5f;
static const uint16_t SPIN_BUFFER_DERATE_THRESHOLD_J = 40U;
static const float SPIN_CAP_DERATE_THRESHOLD_V = 19.0f;
static const float SPIN_LOW_ENERGY_SPEED_SCALE = 0.6f;
#endif

static uint8_t jump_distance_gate_ok(uint8_t jump_id, float measured_distance)
{
    const float distance_min = (float)JumpProfiles[jump_id].distance_min_mm;
    const float distance_max = (float)JumpProfiles[jump_id].distance_max_mm;

    if ((JumpProfiles[jump_id].distance_min_mm == 0U) &&
        (JumpProfiles[jump_id].distance_max_mm == 0U)) {
        return 1U;
    }

    return (measured_distance > distance_min) && (measured_distance < distance_max);
}

static uint8_t jump_any_distance_gate_ok(uint8_t jump_id, float *matched_distance)
{
    if (jump_distance_gate_ok(jump_id, distance) != 0U) {
        *matched_distance = distance;
        return 1U;
    }

    if (jump_distance_gate_ok(jump_id, distance_uart10) != 0U) {
        *matched_distance = distance_uart10;
        return 1U;
    }

    return 0U;
}

/* 遥控丢失提示：投一次蜂鸣（2 s 冷却），避免连续丢帧时响个不停。
   RC_LOST 这个标志是"上电以来是否丢过"的粘性标记，不是"当前是否在线"。 */
void RC_Lost_handler(void)
{
    static TickType_t last_buzzer_tick = 0U;
    TickType_t now = xTaskGetTickCount();

    if ((last_buzzer_tick == 0U) ||
        ((now - last_buzzer_tick) >= RC_LOST_BUZZER_COOLDOWN_TICKS)) {
        Buzzer(Buzzer_Warning, 0U);
        last_buzzer_tick = now;
    }
}

static uint8_t FollowPoseAvailableOrFixForward(void)
{
    if (UnifiedMode_IsSentry()) {
        SystemState.forward = FRONT;
        return 0U;
    }

    if (ChassisPose_IsGimbalOnline() != 0U) {
        return 1U;
    }

    SystemState.forward = FRONT;
    return 0U;
}

void follow_descision(uint8_t id1, uint8_t id2)
{
    float temp_fol_angle[4];
    float follow = chassisPose.yaw;

    if (FollowPoseAvailableOrFixForward() == 0U) {
        return;
    }

    temp_fol_angle[id1] = angle_limit(follow + yaw_mec_angle_offset[id1], -180, 180);
    temp_fol_angle[id2] = angle_limit(follow + yaw_mec_angle_offset[id2], -180, 180);
    SystemState.forward = fabsf(temp_fol_angle[id1]) < fabsf(temp_fol_angle[id2]) ? id1 : id2;
}

static void follow_descision_offset(uint8_t id1, uint8_t id2, float follow_offset_deg)
{
    float temp_fol_angle[4];
    float follow = chassisPose.yaw;

    if (FollowPoseAvailableOrFixForward() == 0U) {
        return;
    }

    temp_fol_angle[id1] =
        angle_limit(follow + yaw_mec_angle_offset[id1] + follow_offset_deg, -180, 180);
    temp_fol_angle[id2] =
        angle_limit(follow + yaw_mec_angle_offset[id2] + follow_offset_deg, -180, 180);
    SystemState.forward = fabsf(temp_fol_angle[id1]) < fabsf(temp_fol_angle[id2]) ? id1 : id2;
}

void follow_adjust(uint8_t id1, uint8_t id2)
{
    float follow = chassisPose.yaw;

    if (FollowPoseAvailableOrFixForward() == 0U) {
        return;
    }

    if (fabsf(angle_limit(yaw_mec_angle_offset[SystemState.forward] + follow, -180, 180)) > 140.0f) {
        float temp_fol_angle[4];

        temp_fol_angle[id1] = angle_limit(yaw_mec_angle_offset[id1] + follow, -180, 180);
        temp_fol_angle[id2] = angle_limit(yaw_mec_angle_offset[id2] + follow, -180, 180);
        SystemState.forward = fabsf(temp_fol_angle[id1]) < fabsf(temp_fol_angle[id2]) ? id1 : id2;
    }
}

/* 决策主入口：每拍把"摇杆/键鼠/导航"翻译成车的目标。分三段：
     ① 速度目标：摇杆（或键鼠）→ 限幅 → 按功率收油 → 写 system_d.lqr_xd[VEL]
     ② 转向目标：摇杆/跟随云台/键鼠 → 写 lqr_xd[YAW] 与 yaww_d
     ③ 附加动作：小陀螺转速、腿长微调、boost、跟随云台的目标角
   这里基本是"读输入 → 算目标"，不发指令；具体力矩由控制层算。
   注意：很多分支受 Class1_inst.ctrl_mode / chassis_mode 影响，读的时候先确认当前模式。 */
void Class1_handler(rc_command_data_t *const cmd, StateRegisterTypedef *const Sm)
{
    int16_t KEYW_S;
    int16_t KEYA_D;
    int16_t KEY_CC;
    int16_t sentry_pc_speed_cmd;
    uint8_t is_sentry = UnifiedMode_IsSentry();
    float follow = is_sentry ? 0.0f : (chassisPose.yaw * PI / 180.0f);
    float sin_yaw;
    static TickType_t last_w_time;
    static TickType_t ctrl_w_hold_start;
    static uint8_t ctrl_w_hold_latched;
    static const TickType_t CTRL_W_REVERSE_SLOPE_HOLD_TICKS = pdMS_TO_TICKS(300U);
    static uint8_t prev_chassis_mode = CHASSIS_NORMAL;
    static uint8_t rotate_exit_dyaw_ramp_active;
    uint8_t rotate_just_entered = (prev_chassis_mode != CHASSIS_ROTATE) &&
                                  (pClass->chassis_mode == CHASSIS_ROTATE);
    uint8_t rotate_just_exited = (prev_chassis_mode == CHASSIS_ROTATE) &&
                                 (pClass->chassis_mode != CHASSIS_ROTATE);
    uint8_t rotate_waiting = (RotateEnterPending != 0U) &&
                             (pClass->chassis_mode != CHASSIS_ROTATE);
    uint8_t ctrl_w_combo = (KeyVal(KEY_CTRL) != 0U) && (KeyVal(KEY_W) != 0U);
    uint8_t normal_rc_input;
    uint8_t normal_pc_input;
    uint8_t rotate_exit_dyaw_ramping;
    uint8_t rotate_exit_linear_hold;

    if (KEY_UPTRIG(KEY_W)) {
        if (xTaskGetTickCount() - last_w_time < 300) {
            ramp_change(&Ramp_WS, SPEEDWS + 0);
            Buzzer(Buzzer_Warning, 0);	
            boost = 1U;
            boost_flag = 1U;
            boost_time = xTaskGetTickCount();
        } else {
            ramp_change(&Ramp_WS, SPEEDWS);
        }
        last_w_time = xTaskGetTickCount();
    }

    if (KEY_UPTRIG(KEY_C)) {
        C_WakeTime = xTaskGetTickCount();
        Buzzer(Buzzer_Warning, 0);
    }
    if (KEY_DOWNTRIG(KEY_C)) {
        SetLegLength(MID);
    }
    if (boost_flag == 1U && KEY_DOWNTRIG(KEY_W)) {
        boost_flag = 0U;
        SetLegLength(MID);
    }

    KEYW_S = Sm->PCKeyBoard.level_key_W - Sm->PCKeyBoard.level_key_S;
    KEYA_D = Sm->PCKeyBoard.level_key_A - Sm->PCKeyBoard.level_key_D;

    if (KEYW_S == 0 && fabsf(Ramp_WS.out) > 50.0f) {
        ramp_calc(&Ramp_WS, -sign(Ramp_WS.out) * SPEEDWS);
    } else {
        ramp_calc(&Ramp_WS, KEYW_S * SPEEDWS);
    }

    KEY_CC = Sm->PCKeyBoard.level_key_C == 0 ? -1 : 1;
    ramp_calc(&Ramp_C, KEY_CC * 550);

    float WSpeed = abs(KEYW_S) * Ramp_WS.out;
    float CSpeed = smooth_filter_update(&Filter_InputC, Ramp_C.out);
    float ADSpeed;
    float avoid_pc_speed;
    float avoid_follow_offset;
    sentry_pc_speed_cmd = GETSPEEDINT16(UnifiedMode_GetNavigationTargetSpeedX());

    if (!ctrl_w_combo) {
        ctrl_w_hold_start = 0U;
        ctrl_w_hold_latched = 0U;
    } else if (ctrl_w_hold_start == 0U) {
        ctrl_w_hold_start = xTaskGetTickCount();
    } else if ((ctrl_w_hold_latched == 0U) &&
               ((xTaskGetTickCount() - ctrl_w_hold_start) >= CTRL_W_REVERSE_SLOPE_HOLD_TICKS)) {
        const uint8_t jump_id = (uint8_t)JUMP_ACT_REVERSE_SLOPE;

        if ((jump_id < (uint8_t)JUMP_ACT_MAX) &&
            (jump_any_distance_gate_ok(jump_id, &distance_jump) != 0U)) {
            (void)action_queue_start_single(ROUTE_JUMP, jump_id);
            ctrl_w_hold_latched = 1U;
            RotateEnterPending = 0U;
        }
    }

    if (pClass->chassis_mode == CHASSIS_AIM) {
        ADYaw = smooth_filter_update(&Filter_InputADyaw, Ramp_ADYaw.out);
    }

    ADSpeed = smooth_filter_update(&Filter_InputAD, KEYA_D * 300.0f);
    avoid_pc_speed = ADSpeed;
    avoid_follow_offset = 0.0f;
    if ((KEYA_D != 0) && (KEYW_S != 0)) {
        avoid_pc_speed = ADSpeed * AVOID_DIAGONAL_SPEED_SCALE;
        avoid_follow_offset =
            (float)(-KEYA_D * KEYW_S) * AVOID_DIAGONAL_YAW_OFFSET_DEG;
    }
    normal_rc_input = is_sentry ?
        (uint8_t)((fabsf((float)cmd->val_ch1) > 2.0f) || (fabsf((float)cmd->val_ch0) > 2.0f)) :
        (uint8_t)((fabsf((float)cmd->val_ch1) > 2.0f) || (fabsf((float)cmd->val_ch2) > 2.0f));
    normal_pc_input = UnifiedMode_HasPcInput(KEYA_D, KEYW_S);

    if (pClass->chassis_mode == CHASSIS_ROTATE) {
        rotate_exit_dyaw_ramp_active = 0U;
    } else if (rotate_just_exited) {
        rotate_exit_dyaw_ramp_active = 1U;
    }
    rotate_exit_linear_hold =
        (rotate_exit_dyaw_ramp_active != 0U) ||
        ((rotate_exit_front_hold_active != 0U) &&
         (ChassisPose_IsGimbalOnline() != 0U) &&
         (fabsf(chassisPose.yaw) > ROTATE_EXIT_LINEAR_YAW_GATE_DEG));

    if (Class1_inst.chassis_mode != CHASSIS_ROTATE) {
        NORMAL_PC(is_input(normal_rc_input, normal_rc_input),
                  is_input(normal_pc_input, normal_pc_input));
    }

    if (fabsf(estimateData.motor.wheel_speed) < 1.0f && Class1_inst.no_input) {
        if (Class1_is_Stable(&Class1_inst) == 0U) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, RST_INTERGAL_SIG), NULL);
            Class1_State_Stable(&Class1_inst);
        }
    } else {
        Class1_State_Unstable(&Class1_inst);
    }

    if (Class1_inst.rst_dis || RefereeChassisPowerOutputEnabled() == 0U) {
        estimateData.odometry = 0.0f;
        system_d.lqr_xd[INT] = 0.0f;
    }

    sin_yaw = sinf(follow - DEGREE_TO_RAD(phase_com + 90.0f * abs(KEYA_D)));

    switch (pClass->chassis_mode) {
        case CHASSIS_NORMAL:
            if (rotate_waiting || rotate_exit_linear_hold) {
                if (rotate_exit_linear_hold != 0U) {
                    RotateModeEnterReset();
                }
                NORMAL_PC(VEL_Set(0), VEL_Set(0));
            } else if ((KeyVal(KEY_C) != 0) && !is_sentry) {
                NORMAL_PC(VEL_Set((SystemState.forward == FRONT ? 1 : -1) * Sm->ch1),
                          VEL_Set((SystemState.forward == FRONT ? 1 : -1) * CSpeed));
            } else {
                NORMAL_PC(VEL_Set((SystemState.forward == FRONT ? 1 : -1) * Sm->ch1),
                          VEL_Set(is_sentry ?
                                      sentry_pc_speed_cmd :
                                      (int16_t)((SystemState.forward == FRONT ? 1 : -1) * WSpeed)));
            }
            if (is_sentry) {
                rotate_exit_front_hold_active = 0U;
                SystemState.forward = FRONT;
            } else if (!pClass->switch_dir) {
                if (rotate_exit_front_hold_active != 0U) {
                    if ((xTaskGetTickCount() - rotate_exit_front_hold_start) < ROTATE_EXIT_FRONT_HOLD_TICKS) {
                        follow_descision(FRONT, FRONT); 
                    } else {
                        rotate_exit_front_hold_active = 0U;
                        follow_descision(FRONT, BACK);
                    }
                } else {
                    follow_adjust(FRONT, BACK);
                }
            }
            if (is_sentry && (pClass->ctrl_mode == CTRL_PC)) {
                system_d.lqr_xd[DYAW] =
                    estimateData.imu.yaw_w +
                    Limiter(UnifiedMode_GetNavigationTargetSpeedW() - estimateData.imu.yaw_w, 1.5f);
                system_d.lqr_xd[YAW] = 0.0f;
            }
            break;

        case CHASSIS_AVOID:
            if (!is_sentry) {
                if (avoid_follow_offset != 0.0f) {
                    follow_descision_offset(LEFT, RIGHT, avoid_follow_offset);
                } else {
                    follow_adjust(LEFT, RIGHT);
                }
                follow = angle_limit(follow + DEGREE_TO_RAD(avoid_follow_offset), -PI, PI);
            } else {
                SystemState.forward = FRONT;
            }
            if (rotate_waiting) {
                NORMAL_PC(VEL_Set(0), VEL_Set(0));
            } else {
#if HEADLESS_MODE
                NORMAL_PC(VEL_Set((SystemState.forward == RIGHT ? 1 : -1) * Sm->ch2),
                          VEL_Set(UnifiedMode_IsSentry() ?
                                      0 :
                                      (int16_t)((SystemState.forward == LEFT ? 1 : -1) * avoid_pc_speed)));
#else
                NORMAL_PC(VEL_Set((SystemState.forward == RIGHT ? 1 : -1) * Sm->ch0),
                          VEL_Set(is_sentry ?
                                      0 :
                                      (int16_t)((SystemState.forward == LEFT ? 1 : -1) * avoid_pc_speed)));
#endif
            }
            break;

        case CHASSIS_ROTATE:
            if (rotate_just_entered) {
                RotateModeEnterReset();
                NORMAL_PC(VEL_Set(0), VEL_Set(0));
            } else {
                NORMAL_PC(VEL_Set(Sm->ch1 * sin_yaw / 620.0f * SPEEDCOFF * (405.0f / 2 * 1e-3f) * 6.0f),
                          VEL_Set(is_sentry ?
                                      0 :
                                      (int16_t)(KEYW_S * sin_yaw * SPEEDCOFF * (405.0f / 2 * 1e-3f) * 6.0f -
                                                KEYA_D * sin_yaw * SPEEDCOFFAD * (405.0f / 2 * 1e-3f) * 6.28f)))
            }

            system_d.lqr_xd[DYAW] = SpinSpeedTargetByPower();
            system_d.lqr_xd[DYAW] =
                estimateData.imu.yaw_w + Limiter(system_d.lqr_xd[DYAW] - estimateData.imu.yaw_w, ROTATE_DYAW_RATE_LIMIT);
            system_d.lqr_xd[YAW] = 0.0f;
            break;

        case CHASSIS_AIM:
            ramp_calc(&Ramp_ADYaw, KEYA_D * 45);
            if (rotate_waiting) {
                NORMAL_PC(VEL_Set(0), VEL_Set(0));
            } else {
                NORMAL_PC(VEL_Set((SystemState.forward == FRONT ? 1 : -1) * Sm->ch1),
                          VEL_Set(is_sentry ?
                                      0 :
                                      (int16_t)((SystemState.forward == FRONT ? 1 : -1) * WSpeed)));
            }
            if (!is_sentry) {
                follow = angle_limit(ADYaw - QEKF_INS.Yaw - yaw_mec_angle_offset[SystemState.forward], -180, 180) * PI / 180.0f;
            }
            break;

        default:
            break;
    }

    if (is_sentry) {
        rotate_exit_dyaw_ramping = rotate_exit_dyaw_ramp_active;
        if (rotate_exit_dyaw_ramping != 0U) {
            system_d.lqr_xd[DYAW] =
                estimateData.imu.yaw_w + Limiter(0.0f - estimateData.imu.yaw_w, ROTATE_EXIT_DYAW_RATE_LIMIT);
            if (fabsf(estimateData.imu.yaw_w) <= ROTATE_EXIT_DYAW_RATE_LIMIT) {
                rotate_exit_dyaw_ramp_active = 0U;
            }
        }
        SentryYawControlUpdate(rotate_exit_dyaw_ramping);
    } else if (pClass->follow) {

        rotate_exit_dyaw_ramping = rotate_exit_dyaw_ramp_active;
        if (rotate_exit_dyaw_ramping != 0U) {
            system_d.lqr_xd[DYAW] =
                estimateData.imu.yaw_w + Limiter(0.0f - estimateData.imu.yaw_w, ROTATE_EXIT_DYAW_RATE_LIMIT);
            if (fabsf(estimateData.imu.yaw_w) <= ROTATE_EXIT_DYAW_RATE_LIMIT) {
                rotate_exit_dyaw_ramp_active = 0U;
            }
        } else {
            system_d.lqr_xd[DYAW] = 0.0f;
        }
        if (rotate_exit_dyaw_ramping != 0U) {
            system_d.lqr_xd[YAW] = 0.0f;
        } else if (new_modle.x[DYAW] > 6.0f) {
            system_d.lqr_xd[YAW] = angle_limit(follow + yaw_mec_angle_offset[SystemState.forward] * 3.14f / 180.0f, 0, 6.28f);
            system_d.lqr_xd[YAW] = Limiter(system_d.lqr_xd[YAW], 3.14f);
        } else if (new_modle.x[DYAW] < -6.0f) {
            system_d.lqr_xd[YAW] = angle_limit(follow + yaw_mec_angle_offset[SystemState.forward] * 3.14f / 180.0f, -6.28f, 0);
            system_d.lqr_xd[YAW] = Limiter(system_d.lqr_xd[YAW], 3.14f);
        } else {
            system_d.lqr_xd[YAW] = angle_limit(follow + yaw_mec_angle_offset[SystemState.forward] * 3.14f / 180.0f, -3.14f, 3.14f);
        }
    }

    prev_chassis_mode = pClass->chassis_mode;
}

static void SentryYawControlUpdate(uint8_t rotate_exit_dyaw_ramping)
{
    ((Class1 *)pClass)->follow = 0U;
    SystemState.forward = FRONT;

    if (rotate_exit_dyaw_ramping != 0U) {
        system_d.lqr_xd[YAW] = 0.0f;
        return;
    }

    if ((pClass->chassis_mode == CHASSIS_NORMAL) &&
        (pClass->ctrl_mode == CTRL_NORMAL)) {
        system_d.lqr_xd[YAW] =
            DEGREE_TO_RAD(angle_limit(system_d.yaw_d - QEKF_INS.Yaw, -180, 180));
        system_d.lqr_xd[DYAW] = 0.0f;
        return;
    }

    system_d.lqr_xd[YAW] = 0.0f;

    if ((pClass->chassis_mode != CHASSIS_ROTATE) &&
        !((pClass->chassis_mode == CHASSIS_NORMAL) && (pClass->ctrl_mode == CTRL_PC))) {
        system_d.lqr_xd[DYAW] = 0.0f;
    }
}

/* PC/导航模式判定：决定这一拍用遥控器摇杆还是键鼠/导航速度。
   哨兵还要看比赛阶段（见 task_decision_state.c 的 EffectiveSwitchR 门控）。 */
void NormalOrPC(void)
{
    if (EffectiveSwitchR == RC_SW_DOWN) {
        ((Class1 *)pClass)->ctrl_mode = CTRL_PC;
    } else if (EffectiveSwitchR == RC_SW_MID) {
        ((Class1 *)pClass)->ctrl_mode = CTRL_NORMAL;
    }
}

/* 速度环设定：把摇杆/键鼠输入转成前进目标速度(m/s)，
   中间要做死区、限幅、加速度限制，并按当前可用功率决定"允许多大的速度误差"。
   这个函数是速度目标的唯一入口，改速度手感就改这里。 */
static void VEL_Set(int16_t input)
{
    float target_vel;
    float velocity_error_limit;
    float vel_now;

    target_vel = input / SPEEDCOFF;

    vel_request_raw = target_vel;

    if (KeyVal(KEY_C) == 0 && KeyVal(KEY_G) == 0) {
        if (boost_flag == 1U) {
            SetLegLength(LOW);
        }
    } else if (KeyVal(KEY_C) == 1) {
        if (xTaskGetTickCount() - C_WakeTime < 800) {
            SetLegLength(MID);
        } else {
            SetLegLength(FLY);
        }
    }

    if (pClass->chassis_mode == CHASSIS_ROTATE) {
        boost_flag = 0U;
    }
    if (system_d.leg_length_mode == FLY &&
        (xTaskGetTickCount() - boost_time > 8000 && boost_flag == 1U)) {
        SetLegLength(MID);
        boost_flag = 0U;
    }
    vel_now = estimateData.motor.wheel_speed;
    velocity_error_limit =
        (VelocityTargetIsDecel(vel_now, target_vel) != 0U) ?
            VelocityDecelLimitByPower() :
            VelocityAccelLimitByPower();

    system_d.lqr_xd[VEL] = target_vel;
    vel_limit_applied = system_d.lqr_xd[VEL];
    system_d.lqr_xd[VEL] =
        vel_now + Limiter(system_d.lqr_xd[VEL] - vel_now, velocity_error_limit);
    vel_target_final = system_d.lqr_xd[VEL];
}

static void is_input(uint8_t key1, uint8_t key2)
{
    Class1_inst.no_input = !(key1 || key2);
}

static void RotateModeEnterReset(void)
{
    ramp_reset(&Ramp_WS);
    ramp_reset(&Ramp_C);
    Filter_InputWS.x_last = 0.0f;
    Filter_InputWS.cnt = 0;
    Filter_InputC.x_last = 0.0f;
    Filter_InputC.cnt = 0;
    system_d.lqr_xd[VEL] = 0.0f;
}

static uint8_t UnifiedMode_HasPcInput(int16_t key_a_d, int16_t key_w_s)
{
    if (UnifiedMode_IsSentry()) {
        return (fabsf(UnifiedMode_GetNavigationTargetSpeedX()) > 0.01f) ||
               (fabsf(UnifiedMode_GetNavigationTargetSpeedW()) > 0.01f);
    }
    return (uint8_t)((key_a_d != 0) || (key_w_s != 0));
}

static float VelocityAccelLimitByPower(void)
{
    return VelocityLimitByPower(VELOCITY_ACCEL_LIMIT_MIN_MPS,
                                VELOCITY_ACCEL_LIMIT_MAX_MPS);
}

static float VelocityDecelLimitByPower(void)
{
    return VelocityLimitByPower(VELOCITY_DECEL_LIMIT_MIN_MPS,
                                VELOCITY_DECEL_LIMIT_MAX_MPS);
}

static float VelocityLimitByPower(float min_limit, float max_limit)
{
#if POWER_CONTROL_ENABLE
    float power_norm;

    if (PowerAllowedW <= VELOCITY_ERROR_LIMIT_POWER_LOW_W) {
        return min_limit;
    }
    if (PowerAllowedW >= VELOCITY_ERROR_LIMIT_POWER_HIGH_W) {
        return max_limit;
    }

    power_norm = (PowerAllowedW - VELOCITY_ERROR_LIMIT_POWER_LOW_W) /
                 (VELOCITY_ERROR_LIMIT_POWER_HIGH_W - VELOCITY_ERROR_LIMIT_POWER_LOW_W);

    return min_limit + power_norm * (max_limit - min_limit);
#else
    (void)min_limit;
    return max_limit;
#endif
}

static uint8_t VelocityTargetIsDecel(float vel_now, float vel_target)
{
    if (fabsf(vel_now) <= VELOCITY_DECEL_DEADBAND_MPS) {
        return 0U;
    }

    if (fabsf(vel_target) < fabsf(vel_now)) {
        return 1U;
    }

    if (((vel_now > VELOCITY_DECEL_DEADBAND_MPS) &&
         (vel_target < -VELOCITY_DECEL_DEADBAND_MPS)) ||
        ((vel_now < -VELOCITY_DECEL_DEADBAND_MPS) &&
         (vel_target > VELOCITY_DECEL_DEADBAND_MPS))) {
        return 1U;
    }

    return 0U;
}

#if POWER_CONTROL_ENABLE
static float LookupSpinSpeedLimit(uint16_t chassis_power_limit)
{
    for (uint8_t i = 0U;
         i < (uint8_t)(sizeof(SPIN_SPEED_LIMIT_TABLE) / sizeof(SPIN_SPEED_LIMIT_TABLE[0]));
         ++i) {
        if (chassis_power_limit < SPIN_SPEED_LIMIT_TABLE[i].upper_power_w) {
            return SPIN_SPEED_LIMIT_TABLE[i].speed_radps;
        }
    }

    return SPIN_SPEED_LIMIT_MAX_RADPS;
}

static uint8_t SpinLowEnergyDerateActive(void)
{
    return (uint8_t)((ext_power_heat_data.buffer_energy < SPIN_BUFFER_DERATE_THRESHOLD_J) ||
                     (pSuperCap->cap_volt < SPIN_CAP_DERATE_THRESHOLD_V));
}
#endif

static float SpinSpeedTargetByPower(void)
{
    float dyaw_target;

#if POWER_CONTROL_ENABLE
    dyaw_target = LookupSpinSpeedLimit(ext_game_robot_status.chassis_power_limit);

    dyaw_target = VAL_MIN(dyaw_target, SPIN_SPEED_LIMIT_HARD_MAX_RADPS);
    if (SpinLowEnergyDerateActive() != 0U) {
        dyaw_target *= SPIN_LOW_ENERGY_SPEED_SCALE;
    }
#else
    dyaw_target = 8.5f;
#endif

    if (UnifiedMode_IsSentry() != 0U) {
        dyaw_target *= SPIN_SENTRY_SPEED_SCALE;
    }

    return dyaw_target;
}
