/*
 * @file  task_control_output.c
 * @brief 控制链的"出口"：功率限制、力矩限幅、电机指令下发、失能。
 *
 * 分工提醒：本文件只做"怎么发出去"和"发之前怎么保护"，不重新算控制量。
 * 三个出口各自负责一种情况：
 *   system_output()  正常/倒地二选一的总开关
 *   VEL_Output()     轮电机的下发（含翻转、限幅）
 *   Motor_off()      失能：力矩清零 + 4 个髋电机进 disable 模式
 *
 * 功率相关的语义不在本文件的注释里重复，完整说明见 docs/power_limit_design.md，
 * 核心三句话：
 *   powerlimit    = 裁判安全功率（减 2 W 裕量，钳在 40~300 W），发给超容/底盘板
 *   PowerAllowedW = 本机内部可以用的上限（裁判功率 + 电容能补的部分）
 *   PowerActualW  = 超容实测功率，只观测，不参与闭环
 */
#include "task_control_internal.h"
#include "task_decision_internal.h"

/* ---- 功率限制用到的门限与系数，全部集中在这里，改之前先看 design 文档 ----
   POWER_FEEDBACK_TIMEOUT_MS   超容多久没反馈就认为离线（拿不到实测功率）
   POWER_REF_SAFE_MIN_W        裁判功率再低也至少给 40 W（不然车根本动不了）
   POWER_ABS_MAX_W             上限 300 W，防止裁判数据异常时无限放大
   POWER_CAP_BONUS_MAX_W       电容最多额外贡献 120 W
   POWER_CAP_BONUS_MIN_V/FULL_V 电压低于 7 V 不给加成，15 V 时给满
   POWER_BUFFER_*              缓冲能量相关的保护与回收斜率（J 为能量单位）
   POWER_PREDICT_*             峰值功率预测用的拟合系数（和速度/加速度相关） */
#define POWER_FEEDBACK_TIMEOUT_MS (100U)
#define POWER_REF_SAFE_MIN_W (40.0f)
#define POWER_ABS_MAX_W (300.0f)
#define POWER_CAP_BONUS_MAX_W (120.0f)
#define POWER_CAP_BONUS_MIN_V (7.0f)
#define POWER_CAP_BONUS_FULL_V (15.0f)
#define POWER_BUFFER_EXTRA_CUTOFF_J (10.0f)
#define POWER_BUFFER_EXTRA_FULL_J (35.0f)
#define POWER_BUFFER_DROP_GUARD_PER_J (0.08f)
#define POWER_BUFFER_RECOVER_GUARD_PER_J (0.10f)
#define POWER_BUFFER_DROP_GUARD_FLOOR (0.50f)
#define POWER_PREDICT_BASE_W (30.0f)
#define POWER_PREDICT_VEL_TARGET_GAIN (17.1647f)
#define POWER_PREDICT_VEL_TARGET_SQ_GAIN (24.6459f)
#define POWER_PREDICT_ACCEL_TIME_S (0.30f)
#define POWER_PREDICT_ACCEL_GAIN (8.0f)
#define POWER_PREDICT_VEL_ACCEL_GAIN (4.0f)

static void LedUpdate(void);
static float CalcRefSafePower(uint16_t referee_power_limit);
static float CalcCapBonus(float cap_volt);
static float CalcBufferExtraGuard(uint16_t buffer_energy, uint8_t ref_online);
static void ApplyWheelTorqueProtection(float *left_cmd, float *right_cmd);

/* 总出口：倒地模式只做失能，其它模式才真正输出轮/髋力矩。
   注意 HIP_ON / WHEEL_ON 是 config.h 里的编译开关，调试单边机构时可以关掉另一半。 */
void system_output(void)
{
    if (pClass->ctrl_mode == CTRL_FALL) {
        Motor_off();
    } else {
        VEL_Output();
#if (HIP_ON)
        /* 髋电机的正负号是按装配方向配的：右侧两个取负，和左侧镜像 */
        DM_Mit_control(hipMotorTorque[LF], -hipMotorTorque[RF], hipMotorTorque[LB], -hipMotorTorque[RB]);
#else
        DM_Mit_control(0, 0, 0, 0);
#endif
    }
}

/* 失能：把 LQR 输出和"已下发指令"记录清零，给轮子发 0 电流，
   再把 4 个髋电机切到 disable 模式（DM8009 需要显式失能才不会继续出力）。
   WheelCmdApplied 也要清，否则功率/扭矩保护会拿旧值判断。 */
void Motor_off(void)
{
    new_modle.u[0] = 0;
    new_modle.u[1] = 0;
    WheelCmdApplied[LEFT] = 0.0f;
    WheelCmdApplied[RIGHT] = 0.0f;
    M3508_CMD(0, 0, powerlimit, 0U);
    for (uint8_t id = 1; id < 5; ++id) {
        disable_motor_mode(id, MIT_MODE);
    }
}

/* 轮电机下发：倒地的中间态（NORMAL2FALL / FALL2NORMAL）一律给 0，
   避免翻身过程中轮子乱转把车带跑。正常时才走限幅 + 下发。
   左右取反是因为两个轮子装在车体两侧，同一个"前进"方向对应相反的电机转向。 */
void VEL_Output(void)
{
    if (pClass->ctrl_mode == CTRL_NORMAL2FALL || pClass->ctrl_mode == CTRL_FALL2NORMAL) {
        WheelCmdApplied[LEFT] = 0.0f;
        WheelCmdApplied[RIGHT] = 0.0f;
        M3508_CMD(0, 0, powerlimit, 0U);
    } else {
#if (WHEEL_ON)
        float left_cmd = -wheelMotorTorque[LEFT];
        float right_cmd = wheelMotorTorque[RIGHT];

        ApplyWheelTorqueProtection(&left_cmd, &right_cmd);
        WheelCmdApplied[LEFT] = left_cmd;
        WheelCmdApplied[RIGHT] = right_cmd;
        M3508_CMD(left_cmd, right_cmd, powerlimit, 0U);
#else
        WheelCmdApplied[LEFT] = 0.0f;
        WheelCmdApplied[RIGHT] = 0.0f;
        CAN_Send(0, 0, 0, 0);
#endif
    }
}

/* 当前转速下，轮电机还能出多大力矩（N·m，输出轴侧）。
   依据是 M3508 的"转速越高、可用力矩越小"特性，这里用一条线性近似：
   基础 6 N·m，转速越大扣得越多，再按两级减速比折回输出轴。
   注意：这不是精确特性曲线，只是保护用的粗估。 */
float MaxTorque(float rpm)
{
    float torqueavaiable = 6.0f;

    torqueavaiable -= Limiter(fabsf(rpm / M3508REDUCTION), 500) * 0.5f / 200.0f;
    return torqueavaiable * BRANDMAOREDUCTION / M3508REDUCTION;
}

/* 判断当前轮力矩是否超过了"这个转速下能出的上限"，超过返回 1。
   调用者拿它做降级（比如功率紧张时先削速度），返回 0 表示正常。 */
uint32_t isTorqueOverLimit(float *u)
{
    if (fabsf(u[0]) > MaxTorque(WheelMotor[LEFT].RealSpeed) ||
        fabsf(u[1]) > MaxTorque(WheelMotor[RIGHT].RealSpeed)) {
        return 1U;
    }
    return 0U;
}

/* 上电自检：用多项式在当前腿长下算一遍 K，和参数表里"同一腿长"的 K 比对。
   两者差超过 1e-3 说明系数表被改坏 / 生成脚本和代码对不上，
   直接 vTaskDelete(NULL) 把控制任务停掉——宁可不动，也不要拿错增益去驱动电机。
   为什么挑 0.165 m：参数表里那个点是标称点，曲线在那里的值与直接存的 K 应该一致。 */
void PolyDataVerify(void)
{
    Generate_K(&new_modle, Poly_data, 0.165f);
    for (int i = 0; i < LQR_NUM_OUTPUT; ++i) {
        for (int j = 0; j < LQR_NUM_STATE; ++j) {
            if (fabsf(new_modle.K[i * LQR_NUM_STATE + j] - K_data[i * LQR_NUM_STATE + j]) > 1e-3f) {
                vTaskDelete(NULL);
                for (;;) {
                }
            }
        }
    }
}

/* 每个控制周期调用（在 system_update 里），算出本拍的三类功率：
     powerlimit    → 后面 M3508_CMD 的第 3 个参数，发给超容/底盘板
     PowerAllowedW → 决策层给速度目标时用来"按功率收油"
     PowerActualW  → 只喂给调试/上位机
   POWER_CONTROL_ENABLE=0 时走简化分支：直接允许到裁判功率，不算电容加成——
   这也是当前 config.h 的默认配置，所以那套 buffer/电容逻辑实际上是"编进来了但没启用"。 */
void power_limit(void)
{
    TickType_t now = xTaskGetTickCount();
    uint8_t ref_online = RefereeDataIsOnline();
    float referee_limit_w = CalcRefSafePower(ext_game_robot_status.chassis_power_limit);
    float cap_bonus_w = 0.0f;
    float buffer_guard = 0.0f;

    powerlimit = (uint16_t)referee_limit_w;

#if !POWER_CONTROL_ENABLE
    PowerBufferBonusW = 0.0f;
    PowerCapOnline =
        (RefereeChassisPowerOutputEnabled() != 0U) &&
        (pSuperCap->timestamp != 0U) &&
        ((now - pSuperCap->timestamp) <= POWER_FEEDBACK_TIMEOUT_MS);
    PowerAllowedW = referee_limit_w;
    PowerActualW = PowerCapOnline ? VAL_MAX(pSuperCap->real_power, 0.0f) : 0.0f;
    PowerPhasePredictW = 0.0f;
    return;
#endif

    PowerBufferBonusW = 0.0f;
    buffer_guard = CalcBufferExtraGuard(ext_power_heat_data.buffer_energy, ref_online);
    PowerPhasePredictW = TargetPeakPowerPredict(estimateData.motor.wheel_speed,
                                                system_d.lqr_xd[VEL]);

    PowerCapOnline =
        (RefereeChassisPowerOutputEnabled() != 0U) &&
        (pSuperCap->timestamp != 0U) &&
        ((now - pSuperCap->timestamp) <= POWER_FEEDBACK_TIMEOUT_MS);

    if (PowerCapOnline) {
        cap_bonus_w = CalcCapBonus(pSuperCap->cap_volt) * buffer_guard;
        PowerActualW = VAL_MAX(pSuperCap->real_power, 0.0f);
    } else {
        PowerActualW = 0.0f;
    }

    PowerAllowedW = referee_limit_w + cap_bonus_w + PowerBufferBonusW;
    PowerAllowedW = float_constrain(PowerAllowedW, POWER_REF_SAFE_MIN_W, POWER_ABS_MAX_W);
    powerlimit = (uint16_t)referee_limit_w;
}

/* 峰值功率预测：拿"当前轮速"和"目标轮速"估一下稳态会用多少瓦。
   公式形状是"基础值 + 速度项(一次+二次) + 加速度项"，系数由实测拟合而来，
   所以它只对这套底盘成立，换电机/换减速比要重新拟合。
   用途：在速度目标变大之前先知道会不会超功率，提前收着点（见 task_decision_input.c 的限速）。 */
float peak_power_estimate(void)
{
    return TargetPeakPowerPredict(estimateData.motor.wheel_speed, system_d.lqr_xd[VEL]);
}

/* 名字沿用旧接口（"底盘先验功率"），实际就是峰值预测，保留是为了不改调用点 */
float ChassisPriorPowerCalc(void)
{
    return peak_power_estimate();
}

float TargetPeakPowerPredict(float vel_now, float vel_target)
{
    float abs_vel_target = fabsf(vel_target);
    float accel_target = fabsf((vel_target - vel_now) / POWER_PREDICT_ACCEL_TIME_S);
    float vel_term = POWER_PREDICT_VEL_TARGET_GAIN * abs_vel_target +
                     POWER_PREDICT_VEL_TARGET_SQ_GAIN * abs_vel_target * abs_vel_target;
    float accel_term = POWER_PREDICT_ACCEL_GAIN * accel_target +
                       POWER_PREDICT_VEL_ACCEL_GAIN * abs_vel_target * accel_target;
    float predict_w;

    predict_w = POWER_PREDICT_BASE_W + vel_term + accel_term;
    return float_constrain(predict_w, 0.0f, 300.0f);
}

/* 底盘灯/UI 的腿长档位指示：把连续腿长离散成 0/1/2 三档给 UI 用 */
void control_update_led(void)
{
    LedUpdate();
}

/* 灯效：isAvoid 为 2 表示"这一拍刚触发过 boost"，闪一下；否则表示是否处于避障模式。
   Leglength 按腿长分三档。这些字段由 UI 任务读走，本函数只管填。 */
static void LedUpdate(void)
{
    if (boost == 1U) {
        LedInfo.isAvoid = 2U;
        boost = 0U;
    } else {
        LedInfo.isAvoid = (pClass->chassis_mode == CHASSIS_AVOID);
    }

    if (GetLegLength() > 0.20f) {
        LedInfo.Leglength = 2U;
    } else if (GetLegLength() > 0.15f) {
        LedInfo.Leglength = 1U;
    } else {
        LedInfo.Leglength = 0U;
    }
}

/* 裁判安全功率 = 裁判给的限功率 − 2 W 裕量，再钳到 [40, 300] W。
   为什么减 2 W：裁判回传有延迟和量化误差，贴着上限跑容易被判超功率扣血。 */
static float CalcRefSafePower(uint16_t referee_power_limit)
{
    return float_constrain((float)referee_power_limit - 2.0f,
                           POWER_REF_SAFE_MIN_W,
                           POWER_ABS_MAX_W);
}

/* 电容能白送多少功率：按电压线性归一化（7 V 起步、15 V 满额），
   再平方一下让"电压高时加成涨得更快"，这就是 norm*norm 的来历；上限 120 W。 */
static float CalcCapBonus(float cap_volt)
{
    float norm = float_constrain((cap_volt - POWER_CAP_BONUS_MIN_V) /
                                     (POWER_CAP_BONUS_FULL_V - POWER_CAP_BONUS_MIN_V),
                                 0.0f, 1.0f);

    return norm * norm * POWER_CAP_BONUS_MAX_W;
}

/* 缓冲能量的"额外功率保护"，返回 0~1 的折扣系数（越小越保守）。同时看两件事：
     ① 余量 headroom：缓冲能量 <10 J 完全不给额外功率，>35 J 才允许拉满；
     ② 掉电斜率 drop_guard：缓冲能量掉得越快折扣压得越狠（每掉 1 J 扣 0.08），
        回充时慢慢放开（每涨 1 J 加 0.10），下限 0.5。
   两者取小，最后乘到电容加成上。裁判离线时直接返回 0 并复位内部状态——
   没有裁判数据就没有"还剩多少电"的概念，不能冒险。
   注意函数里的 static 变量是跨周期记忆，只允许在单一任务里调用。 */
static float CalcBufferExtraGuard(uint16_t buffer_energy, uint8_t ref_online)
{
    static uint8_t initialized = 0U;
    static uint16_t last_buffer_energy = 0U;
    static float drop_guard = 1.0f;
    float headroom_guard;

    if (ref_online == 0U) {
        initialized = 0U;
        drop_guard = 0.0f;
        return 0.0f;
    }

    if (initialized == 0U) {
        last_buffer_energy = buffer_energy;
        drop_guard = 1.0f;
        initialized = 1U;
    } else if (buffer_energy < last_buffer_energy) {
        drop_guard -= (float)(last_buffer_energy - buffer_energy) * POWER_BUFFER_DROP_GUARD_PER_J;
    } else if (buffer_energy > last_buffer_energy) {
        drop_guard += (float)(buffer_energy - last_buffer_energy) * POWER_BUFFER_RECOVER_GUARD_PER_J;
    }

    drop_guard = float_constrain(drop_guard, POWER_BUFFER_DROP_GUARD_FLOOR, 1.0f);
    last_buffer_energy = buffer_energy;
    headroom_guard = float_constrain(((float)buffer_energy - POWER_BUFFER_EXTRA_CUTOFF_J) /
                                         (POWER_BUFFER_EXTRA_FULL_J - POWER_BUFFER_EXTRA_CUTOFF_J),
                                     0.0f, 1.0f);

    return VAL_MIN(headroom_guard, drop_guard);
}

/* 下发前按"当前转速对应的可用力矩"左右各自限幅。
   注意是分别用左右轮自己的转速算上限，所以转弯时两侧允许的最大力矩可以不同。 */
static void ApplyWheelTorqueProtection(float *left_cmd, float *right_cmd)
{
    float left_limit;
    float right_limit;
    left_limit = MaxTorque(WheelMotor[LEFT].RealSpeed);
    right_limit = MaxTorque(WheelMotor[RIGHT].RealSpeed);

    *left_cmd = float_constrain(*left_cmd, -left_limit, left_limit);
    *right_cmd = float_constrain(*right_cmd, -right_limit, right_limit);
}
