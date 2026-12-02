/*
 * @file  task_decision_state.c
 * @brief 把"人手上的动作"翻译成状态机事件：拨杆、拨轮、按键、组合键。
 *
 * 这一层不决定"要不要跳"，只决定"要不要发事件给状态机"；真正的行为在
 * qm_FSM/directory1/decision.c 里。事件名形如 SwitchR_up_SIG、Switch_rotate_SIG、
 * SINGLE_STAGE_SIG……都是 QM 生成的信号枚举。
 *
 * 三个容易踩的点：
 *   ① 拨杆的"实际值"不一定是物理值：哨兵模式下右下档要受比赛阶段门控（见 resolve_effective_switchr）
 *   ② 裁判系统断电/掉线时，底盘输出被禁用，此时代码会强行走上档保护
 *   ③ 组合键（两拨杆上档 + 摇杆特定方向）要连续保持约 60 拍才生效，且有闩锁防重复触发
 */
#include "task_decision_internal.h"

extern float distance;
extern float distance_uart10;

/* 允许进入小陀螺的轮速门限(m/s)：车还在跑就别进去，否则一进去就打滑甩尾 */
static const float ROTATE_ENTER_SPEED_TH = 0.2f;

/* 裁判"比赛进行中"的阶段编号：4 = 比赛中。哨兵的导航/PC 控制只在这个阶段放行 */
#define GAME_PROGRESS_RUNNING (4U)

/* 距离门：跳跃动作只允许在 [distance_min_mm, distance_max_mm] 这个窗口内触发。
   窗口两个值都是 0 表示"这套动作不限制距离"，直接放行。 */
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

/* 两路测距任一路落在窗口内就算通过，并把命中的那个距离回填给调用者
   （跳跃参数里的"距离"用的是实际测到的那一路，不是固定值）。 */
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

/* 请求进入小陀螺：车还在高速时不硬进，而是挂一个"待进入"标记，
   等轮速降到门限以下再由主循环补投事件——这样不会因为车快就一直进不去。 */
static void request_rotate_enter(uint8_t rotate_speed_ready)
{
    if (Class1_inst.chassis_mode == CHASSIS_ROTATE) {
        return;
    }

    if (rotate_speed_ready) {
        QACTIVE_POST(AO_Class1, Q_NEW(QEvt, Switch_rotate_SIG), NULL);
    } else {
        RotateEnterPending = 1U;
    }
}

/* 同一个按键"在陀螺里就退出、不在就进入"，所以叫 toggle */
static void request_rotate_toggle(uint8_t rotate_speed_ready)
{
    if (Class1_inst.chassis_mode == CHASSIS_ROTATE) {
        QACTIVE_POST(AO_Class1, Q_NEW(QEvt, Switch_rotate_SIG), NULL);
    } else {
        request_rotate_enter(rotate_speed_ready);
    }
}

/* 手动上台阶：安全档位锁定中不允许；已经处在"准备爬"阶段就继续发 ROUTE_CLIMB_SIG，
   否则新起一条 20 cm 单板爬坡动作 */
static void request_manual_step_climb(void)
{
    if (system_d.leg_length_mode == SAFE || system_d.lock != 0) {
        return;
    }

    if (pClass->climb_step_desire == 1U) {
        QACTIVE_POST(AO_Class1, Q_NEW(QEvt, ROUTE_CLIMB_SIG), NULL);
    } else {
        (void)action_queue_start_single(ROUTE_CLIMB, CLIMB_ACT_STEP_20CM_SINGLE);
    }
}

/* 哨兵用：触发"自动上单级台阶"（single-stage）流程。
   已经在流程里（desire 或 single_stage 非 0）就不重复触发。 */
static void request_auto_single_stage(void)
{
    if (system_d.lock != 0 ||
        pClass->single_stage_desire != 0U ||
        pClass->single_stage != 0U) {
        return;
    }

    QACTIVE_POST(AO_Class1, Q_NEW(QEvt, SINGLE_STAGE_SIG), NULL);
}

/* 把"物理拨杆位置"折算成"实际生效位置"。
   唯一的改动：哨兵 + 右下档 + 比赛没在进行 → 当成上档（保护），
   这样赛前即使把右拨杆推到底也不会进入导航控制，也就不会乱跑。 */
static uint8_t resolve_effective_switchr(uint8_t physical_switchr)
{
    if ((UnifiedMode_IsSentry() != 0U) &&
        (physical_switchr == RC_SW_DOWN) &&
        (ext_game_status.game_progress != GAME_PROGRESS_RUNNING)) {
        return RC_SW_UP;
    }

    return physical_switchr;
}

/* 按"实际生效的拨杆位置"投对应事件。
   附带一个小动作：哨兵比赛开始后（物理下档 + 生效下档 + 阶段=4）会自动解锁，
   让哨兵能自己起身进场；中档不会触发解锁。 */
static void post_effective_switchr_event(uint8_t physical_switchr, uint8_t effective_switchr)
{
    QEvt *pevt;

    if ((UnifiedMode_IsSentry() != 0U) &&
        (physical_switchr == RC_SW_DOWN) &&
        (effective_switchr == RC_SW_DOWN) &&
        (ext_game_status.game_progress == GAME_PROGRESS_RUNNING)) {
        Class1_inst.locked = 0U;
    }

    switch (effective_switchr) {
        case RC_SW_UP:
            pevt = Q_NEW(QEvt, SwitchR_up_SIG);
            break;
        case RC_SW_MID:
            pevt = Q_NEW(QEvt, SwitchR_mid_SIG);
            break;
        case RC_SW_DOWN:
        default:
            pevt = Q_NEW(QEvt, SwitchR_down_SIG);
            break;
    }
    QACTIVE_POST(AO_Class1, pevt, NULL);
}

/* 状态机初始化：上电先假定"右拨杆在上档"（保护位），避免一上电就进控制模式 */
void state_machine_initialize(StateRegisterTypedef *const state)
{
    state->SW_R = RC_SW_UP;
    EffectiveSwitchR = RC_SW_UP;
}

/* 每拍调用一次（决策任务里），把遥控器状态翻译成事件。整段可以按顺序分成 6 块：
     ① 裁判供电门控：裁判断电/离线 → 强行走上档保护；恢复后延迟 3 s 再还原拨杆位置
        （为什么要等 3 s：上电瞬间拨杆可能停在中间，立刻还原会误触发模式切换）
     ② 把拨杆/通道/键鼠写进 Sm，供打包发给上板（上板靠这些判断云台模式）
     ③ 右拨杆变化 → 投 SwitchR_* 事件
     ④ 左拨杆变化 → 投 SwitchL_* / 小陀螺事件
     ⑤ 拨轮 ch4 上升沿 → 步兵手动爬坡、哨兵自动单级、上下档切小陀螺
     ⑥ 组合键与按键：PC 模式下的一堆按键（R/F/G/Q/E/X/SHIFT/V），
        以及"两拨杆上档 + 摇杆"的组合，用来切统一模式/云台 PC 模式/锁定
   末尾那段 rotate_request_active 是"待进入小陀螺"的补投逻辑：
   之前因为车速太快没进去的请求，等车慢下来再补发。 */
void state_machine_update(StateRegisterTypedef *const Sm, rc_command_data_t *const cmd, rc_command_data_t *const cmd_last)
{
    static uint32_t last = 1U;
    static int32_t rst_cnt = 0;
    static int32_t rst_cnt_v = 0;
    static uint8_t rst_toggle_latched = 0U;
    static int32_t mode_switch_cnt = 0;
    static uint8_t mode_switch_latched = 0U;
    static uint8_t switchr_restore_pending = 0U;
    static TickType_t switchr_restore_start_tick = 0U;
    static uint8_t switchr_restore_target = RC_SW_UP;
    static uint8_t last_effective_switchr = RC_SW_UP;
    uint8_t power_output_enabled = RefereeChassisPowerOutputEnabled();
    uint8_t power_output_restored = (last == 0U) && (power_output_enabled != 0U);
    uint8_t requested_switchr = resolve_effective_switchr(cmd->level_switchR);
    uint8_t effective_switchr;
    uint8_t posted_switchr_event = 0U;
    uint8_t rotate_request_active;
    uint8_t rotate_speed_ready;
    uint8_t mode_switch_combo =
        (cmd->level_switchL == RC_SW_UP) &&
        (cmd->level_switchR == RC_SW_UP) &&
        (cmd->val_ch2 < -450) &&
        (cmd->val_ch3 > 450) &&
        (cmd->val_ch0 > 450) &&
        (cmd->val_ch1 > 450);
    uint8_t reset_combo =
        (cmd->level_switchL == RC_SW_UP) &&
        (cmd->level_switchR == RC_SW_UP) &&
        (cmd->val_ch2 > 450) &&
        (cmd->val_ch3 > 450) &&
        (cmd->val_ch0 < -450) &&
        (cmd->val_ch1 > 450);

    Sm->heat = ext_power_heat_data.shooter_17mm_barrel_heat <
               (ext_game_robot_status.shooter_barrel_heat_limit - 70);
    Sm->robotid = ext_game_robot_status.robot_id;
    Sm->SW_L = cmd->level_switchL;

    /* ① 裁判供电门控：一旦发现"底盘输出被裁判禁用"，立刻按上档处理（保护优先）。
       恢复供电后并不立即还原，而是启动一个 3 s 的"还原计时"，
       期间如果拨杆又动了就重新计时——避免上电瞬间拨杆回弹导致误判。 */
    if ((last != 0U) && (power_output_enabled == 0U)) {
        switchr_restore_pending = 0U;
        switchr_restore_target = RC_SW_UP;
        post_effective_switchr_event(cmd->level_switchR, RC_SW_UP);
        posted_switchr_event = 1U;
    } else if (power_output_restored && requested_switchr != RC_SW_UP) {
        switchr_restore_pending = 1U;
        switchr_restore_start_tick = xTaskGetTickCount();
        switchr_restore_target = requested_switchr;
    }

    if (switchr_restore_pending != 0U) {
        if ((power_output_enabled == 0U) || (requested_switchr == RC_SW_UP)) {
            switchr_restore_pending = 0U;
            switchr_restore_target = RC_SW_UP;
        } else if (requested_switchr != switchr_restore_target) {
            switchr_restore_start_tick = xTaskGetTickCount();
            switchr_restore_target = requested_switchr;
        } else if ((xTaskGetTickCount() - switchr_restore_start_tick) >= pdMS_TO_TICKS(3000U)) {
            switchr_restore_pending = 0U;
            post_effective_switchr_event(cmd->level_switchR, switchr_restore_target);
            posted_switchr_event = 1U;
        }
    }

    effective_switchr =
        ((power_output_enabled != 0U) && (switchr_restore_pending == 0U)) ? requested_switchr : RC_SW_UP;
    EffectiveSwitchR = effective_switchr;
    last = power_output_enabled;
    rotate_speed_ready = fabsf(estimateData.motor.wheel_speed) < ROTATE_ENTER_SPEED_TH;

    /* ② 把当前输入镜像到 Sm：这些字段随后会被打包成 CAN 帧发给云台板，
       所以这里只做"如实拷贝"，不要在这里加逻辑。键鼠只在右下档（PC/导航）才填。 */
    switch (effective_switchr) {
        case RC_SW_UP:
            Sm->SW_R = RC_SW_UP;
            break;
        case RC_SW_MID:
            Sm->SW_R = RC_SW_MID;
            break;
        case RC_SW_DOWN:
            Sm->SW_R = RC_SW_DOWN;
            memcpy(&Sm->PCKeyBoard, &cmd->PCKeyBoard, 2);
            Sm->mouse_x = rc_get_mouse_speed(&rcRecData, MOUSE_X);
            Sm->mouse_y = -rc_get_mouse_speed(&rcRecData, MOUSE_Y);
            Sm->press_left = cmd->press_left;
            Sm->press_right = cmd->press_right;
            break;
    }

    Sm->ch0 = cmd->val_ch0;
    Sm->ch1 = cmd->val_ch1;
    Sm->ch2 = cmd->val_ch2;
    Sm->ch3 = cmd->val_ch3;
    Sm->ch4 = cmd->val_ch4;

    /* ③ 右拨杆只在"位置发生变化"时投事件（边沿触发），不是每拍都投，
       否则状态机会被同一条信号反复驱动，行为会乱。 */
    if ((posted_switchr_event == 0U) &&
        (power_output_enabled != 0U) &&
        (switchr_restore_pending == 0U) &&
        (power_output_restored == 0U) &&
        (last_effective_switchr != effective_switchr)) {
        post_effective_switchr_event(cmd->level_switchR, effective_switchr);
    }
    last_effective_switchr = effective_switchr;

    /* ④ 左拨杆：上档 = 请求飞坡（未锁定时）、中档 = 切小陀螺、下档 = 仅作修饰档。
       中档如果车速太快进不去，就置 RotateEnterPending 等下一拍再试。 */
    if (cmd_last->level_switchL != cmd->level_switchL) {
        QEvt *pevt;
        switch (cmd->level_switchL) {
            case RC_SW_UP:
                if (RotateEnterPending && Class1_inst.chassis_mode != CHASSIS_ROTATE) {
                    RotateEnterPending = 0U;
                }
                if (system_d.lock == 0) {
                    navigation_flyslope_request();
                }
                pevt = Q_NEW(QEvt, SwitchL_up_SIG);
                break;
            case RC_SW_MID:
                pevt = NULL;
                if (Class1_inst.chassis_mode == CHASSIS_ROTATE) {
                    pevt = Q_NEW(QEvt, Switch_rotate_SIG);
                } else if (rotate_speed_ready) {
                    pevt = Q_NEW(QEvt, Switch_rotate_SIG);
                } else {
                    RotateEnterPending = 1U;
                }
                break;
            case RC_SW_DOWN:
            default:
                if (RotateEnterPending && Class1_inst.chassis_mode != CHASSIS_ROTATE) {
                    RotateEnterPending = 0U;
                }
                pevt = Q_NEW(QEvt, SwitchL_down_SIG);
                break;
        }
        if (pevt != NULL) {
            QACTIVE_POST(AO_Class1, pevt, NULL);
        }
    }

    if (pClass->chassis_mode == CHASSIS_ROTATE) {
        SetLegLength(LOW);
    } 
    /* ⑤ 拨轮 ch4：只在"从中间越过 ±500"的那一拍响应（上升沿），
       向下 = 步兵手动爬坡 / 哨兵自动单级台阶；向上 = 切换小陀螺。
       用边沿而不是电平，是为了让"一直推着拨轮"不会连续触发。 */
    if (abs(cmd->val_ch4) > 500 && abs(cmd_last->val_ch4) < 500) {
        if (cmd->val_ch4 < -500) {
            if (UnifiedMode_IsSentry()) {
                request_auto_single_stage();
            } else {
                request_manual_step_climb();
            }
        } else {
            request_rotate_toggle(rotate_speed_ready);
        }
    }

    if ((cmd->level_switchR == RC_SW_UP) && KeyVal(KEY_V)) {
        extern void RstGimbal_V(void);

        rst_cnt_v++;
        if (rst_cnt_v > 60) {
            RstGimbal_V();
            rst_cnt_v = 0;
        }
    } else {
        rst_cnt_v = 0;
    }

    /* ⑥ PC/导航模式下的按键区（键鼠）。所有按键都走"边沿触发"：
         SHIFT 进入小陀螺、R 手动爬坡、Q/E 切腿长、X 换朝向、G 双级爬坡、F 跳 5 cm 台阶
       这些是比赛时的快捷键，改之前先和操作手确认习惯。 */
    if (effective_switchr == RC_SW_DOWN) {
        int32_t KeyA_D = KeyVal(KEY_A) || KeyVal(KEY_D);
        int32_t KeyW_S = KeyVal(KEY_W) || KeyVal(KEY_S);

        if (KeyA_D) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, AD_pressed_SIG), NULL);
        } else if (KeyW_S || Class1_inst.chassis_mode == CHASSIS_AVOID) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, WS_pressed_SIG), NULL);
        }

        if (UPTRIG(KeyVal(KEY_SHIFT), KeyValLast(KEY_SHIFT)) &&
            Class1_inst.chassis_mode != CHASSIS_ROTATE) {
            request_rotate_enter(rotate_speed_ready);
        } else if (KEY_DOWNTRIG(KEY_SHIFT) && Class1_inst.chassis_mode == CHASSIS_ROTATE) {
            QEvt *pevt = Q_NEW(QEvt, Switch_rotate_SIG);
            QACTIVE_POST(AO_Class1, pevt, NULL);
        }

        if (system_d.leg_length_mode != SAFE && system_d.lock == 0) {
            if (KEY_UPTRIG(KEY_R)) {
                request_manual_step_climb();
            }
            if (KeyVal(KEY_Q)) {
                SetLegLength(SHOOT_BUFF);
            } else if (KEY_DOWNTRIG(KEY_E)) {
                SetLegLength(MID);
            }
        }

        if (UPTRIG(KeyVal(KEY_X), KeyValLast(KEY_X))) {
            QEvt *pevt = Q_NEW(QEvt, SWITCH_DIR_SIG);
            QACTIVE_POST(AO_Class1, pevt, NULL);
        }

        if (UPTRIG(KeyVal(KEY_G), KeyValLast(KEY_G))) {
            if ((pClass->climb_step_desire == 1U) &&
                (pClass->action_cmd.route == (uint8_t)ROUTE_CLIMB) &&
                (pClass->action_cmd.action_id == (uint8_t)CLIMB_ACT_STEP_20CM_SINGLE)) {
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, ROUTE_CLIMB_SIG), NULL);
            } else {
                ActionCmd_t first = {(uint8_t)ROUTE_CLIMB, (uint8_t)CLIMB_ACT_STEP_20CM_DOUBLE};
                ActionCmd_t second = {(uint8_t)ROUTE_CLIMB, (uint8_t)CLIMB_ACT_STEP_15CM};
                (void)action_queue_start_combo(first, second);
            }
        }

        if (KEY_UPTRIG(KEY_F) && (pClass->jump_start == 0)) {
            uint8_t jump_started = 0U;
            const uint8_t jump_id = (uint8_t)JUMP_ACT_STEP_5CM;

            if ((jump_id < (uint8_t)JUMP_ACT_MAX) &&
                (jump_any_distance_gate_ok(jump_id, &distance_jump) != 0U)) {
                jump_started = action_queue_start_single(ROUTE_JUMP, jump_id);
            }
            (void)jump_started;
        }
    }

    if (cmd->val_ch2 > 450 &&
        cmd->val_ch0 + cmd->val_ch1 + cmd->val_ch3 < -3 * 450 &&
        !(cmd_last->val_ch2 > 450 &&
          cmd_last->val_ch0 + cmd_last->val_ch1 + cmd_last->val_ch3 < -3 * 450)) {
        if (Class1_inst.ctrl_mode == CTRL_FALL) {
            Class1_inst.locked = !Class1_inst.locked;
            if (Class1_inst.locked) {
                Buzzer(Off, 0);
            } else {
                Buzzer(BuzeerInit, 0);
            }
        }
    }

    /* 两拨杆同时上档 + 摇杆特定方向 = 隐藏组合键。必须连续保持约 60 拍（≈0.85 s）才生效，
       并用 latched 标记防止"一直保持就反复触发"。 */
    if (mode_switch_combo) {
        if (mode_switch_latched == 0U) {
            mode_switch_cnt++;
            if (mode_switch_cnt > 60) {
                UnifiedMode_Toggle();
                mode_switch_cnt = 0;
                mode_switch_latched = 1U;
            }
        }
    } else {
        mode_switch_cnt = 0;
        mode_switch_latched = 0U;
    }

    if (reset_combo) {
        extern void ToggleGimbalPcMode(void);

        if (pClass->ctrl_mode == CTRL_FALL && rst_toggle_latched == 0U) {
            rst_cnt++;
            if (rst_cnt > 60) {
                ToggleGimbalPcMode();
                rst_cnt = 0;
                rst_toggle_latched = 1U;
            }
        } else if (rst_toggle_latched == 0U) {
            rst_cnt = 0;
        }
    } else {
        rst_cnt = 0;
        rst_toggle_latched = 0U;
    }

    rotate_request_active = (cmd->level_switchL == RC_SW_MID) ||
                            (cmd->val_ch4 > 500) ||
                            ((effective_switchr == RC_SW_DOWN) && (KeyVal(KEY_SHIFT) != 0));
    if (!rotate_request_active && Class1_inst.chassis_mode != CHASSIS_ROTATE) {
        RotateEnterPending = 0U;
    } else if (RotateEnterPending && Class1_inst.chassis_mode == CHASSIS_ROTATE) {
        RotateEnterPending = 0U;
    } else if (RotateEnterPending && rotate_speed_ready && Class1_inst.chassis_mode != CHASSIS_ROTATE) {
        QACTIVE_POST(AO_Class1, Q_NEW(QEvt, Switch_rotate_SIG), NULL);
        RotateEnterPending = 0U;
    }
}
