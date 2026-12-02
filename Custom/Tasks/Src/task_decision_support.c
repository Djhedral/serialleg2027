/*
 * @file  task_decision_support.c
 * @brief 决策侧的"支撑层"：动作队列与参数表、板间通信、统一模式（步兵/哨兵）、导航桥。
 *
 * 这个文件是任务层里最大的一个，内容按块看：
 *   ① 全局对象   g_decision_runtime、StateMachine、BoardCommSend、SystemState
 *   ② 参数表     JumpProfiles[] / ClimbProfiles[]（跳跃与爬坡的全部手感参数都在这里）
 *   ③ 动作队列   action_queue_*：把"上跳/爬台阶"的请求排队，一次只跑一个动作
 *   ④ 板间通信   BoardComm_InfoUpdate()：通过 hfdcan3 把状态发云台（0x100/0x314/0x315/0x316）
 *   ⑤ 统一模式   UnifiedMode_*：同一套固件在步兵/哨兵之间切换，包括 USB 导航收发
 *   ⑥ 腿长接口   SetLegLength / GetLegLength：档位切换与安全锁
 *   ⑦ 裁判交互   RefereeCommTask：20 ms 周期给裁判发交互帧
 *
 * 维护提示：参数类改动优先改这里的数据表（②），不要再往业务代码里塞魔数；
 * 动作队列（③）是"单动作"模型，不支持并行两个动作，加新动作要复用 ROUTE_* 机制。
 */
#include "task_decision_internal.h"
#include "RefereeTrans.h"
#include "main.h"
#include "robot_profile.h"
#include "can_driver.h"
#include <math.h>
#include <string.h>

/* 决策侧运行期状态（成员含义见 task_decision_internal.h），这里是唯一定义点 */
decision_runtime_t g_decision_runtime = {0};

/* USB CDC 发送函数在 usbd_cdc_if.c 里，直接声明避免把 USB 头引进来 */
uint8_t CDC_Transmit_HS(uint8_t *Buf, uint16_t Len);

/* 三个全局对象：状态机结构、发给云台板的载荷、整车运行标志 */
StateRegisterTypedef StateMachine;
BoardCommSendTypedef BoardCommSend;
system_state_t SystemState;

int16_t send_speed;
float distance_jump = 0.0f;
uint8_t enable_land = 1U;

JumpProfile_t JumpProfiles[JUMP_ACT_MAX] = {
    [JUMP_ACT_DEBUG] = {
        .push_ticks = 10U,
        .flight_ticks = 10U,
        .land_ticks = 5U,
        .action_wait_ticks = 10U,
        .action_wait_speed = 0.0f,
        .approach_speed = 0.0f,
        .approach_speed_max = 2.5f,
        .land_leg_length_m = 0.170f,
        .land_exit_leg_length_m = 0.155f,
        .jump_limit_distance_mm = 0U,
        .distance_min_mm = 0U,
        .distance_max_mm = 0U,
        .push_leg_force = 100.0f,
        .flight_leg_force = -850.0f,
        .flight_hip_kp = 5.0f,
        .flight_hip_kd = 1.0f,
        .flight_hip_limit = 5.0f,
        .enable_land = 1U,
    },
    [JUMP_ACT_IN_PLACE] = {
        .push_ticks = 10U,
        .flight_ticks = 20U,
        .land_ticks = 30U,
        .action_wait_ticks = 6U,
        .action_wait_speed = 0.0f,
        .approach_speed = 0.20f,
        .approach_speed_max = 0.80f,
        .land_leg_length_m = 0.17f,
        .land_exit_leg_length_m = 0.17f,
        .jump_limit_distance_mm = 0U,
        .distance_min_mm = 0U,
        .distance_max_mm = 0U,
        .push_leg_force = 160.0f,
        .flight_leg_force = -850.0f,
        .flight_hip_kp = 5.0f,
        .flight_hip_kd = 1.0f,
        .flight_hip_limit = 5.0f,
        .enable_land = 1U,
    },
    [JUMP_ACT_REVERSE_SLOPE] = {
        .push_ticks = 10U,
        .flight_ticks = 25U,
        .land_ticks = 15U,
        .action_wait_ticks = 5U,
        .action_wait_speed = 0.0f,
        .approach_speed = 1.5f,
        .approach_speed_max = 2.5f,
        .land_leg_length_m = 0.16f,
        .land_exit_leg_length_m = 0.155f,
        .jump_limit_distance_mm = 600U,
        .distance_min_mm = 670U,
        .distance_max_mm = 760U,
        .push_leg_force = 400.0f,
        .flight_leg_force = -850.0f,
        .flight_hip_kp = 5.0f,
        .flight_hip_kd = 1.0f,
        .flight_hip_limit = 5.0f,
        .enable_land = 0U,
    },
    [JUMP_ACT_STEP_20CM] = {
        .push_ticks = 10U,
        .flight_ticks = 12U,
        .land_ticks = 20U,
        .action_wait_ticks = 5U,
        .action_wait_speed = 0.0f,
        .approach_speed = 1.0f,
        .approach_speed_max = 2.0f,
        .land_leg_length_m = 0.17f,
        .land_exit_leg_length_m = 0.155f,
        .jump_limit_distance_mm = 350U,
        .distance_min_mm = 400U,
        .distance_max_mm = 450U,
        .push_leg_force = 200.0f,
        .flight_leg_force = -880.0f,
        .flight_hip_kp = 5.0f,
        .flight_hip_kd = 1.0f,
        .flight_hip_limit = 5.0f,
        .enable_land = 1U,
    },
    [JUMP_ACT_TWO_STEP] = {
        .push_ticks = 10U,
        .flight_ticks = 12U,
        .land_ticks = 20U,
        .action_wait_ticks = 5U,
        .action_wait_speed = 0.0f,
        .approach_speed = 1.0f,
        .approach_speed_max = 2.0f,
        .land_leg_length_m = 0.17f,
        .land_exit_leg_length_m = 0.155f,
        .jump_limit_distance_mm = 350U,
        .distance_min_mm = 450U,
        .distance_max_mm = 500U,
        .push_leg_force = 115.0f,
        .flight_leg_force = -880.0f,
        .flight_hip_kp = 5.0f,
        .flight_hip_kd = 1.0f,
        .flight_hip_limit = 5.0f,
        .enable_land = 1U,
    },
    [JUMP_ACT_STEP_5CM] = {
        .push_ticks = 10U,
        .flight_ticks = 12U,
        .land_ticks = 6U,
        .action_wait_ticks = 5U,
        .action_wait_speed = 0.0f,
        .approach_speed = 0.0f,
        .approach_speed_max = 2.0f,
        .land_leg_length_m = 0.155f,
        .land_exit_leg_length_m = 0.13f,
        .jump_limit_distance_mm = 350U,
        .distance_min_mm = 0U,
        .distance_max_mm = 0U,
        .push_leg_force = 150.0f,
        .flight_leg_force = -700.0f,
        .flight_hip_kp = 5.0f,
        .flight_hip_kd = 1.0f,
        .flight_hip_limit = 5.0f,
        .enable_land = 1U,
    },
    [JUMP_ACT_REVERSE_SLOPE_NO_DISTANCE] = {
        .push_ticks = 10U,
        .flight_ticks = 25U,
        .land_ticks = 15U,
        .action_wait_ticks = 5U,
        .action_wait_speed = 0.0f,
        .approach_speed = 1.5f,
        .approach_speed_max = 2.5f,
        .land_leg_length_m = 0.16f,
        .land_exit_leg_length_m = 0.155f,
        .jump_limit_distance_mm = 0U,
        .distance_min_mm = 0U,
        .distance_max_mm = 0U,
        .push_leg_force = 400.0f,
        .flight_leg_force = -850.0f,
        .flight_hip_kp = 5.0f,
        .flight_hip_kd = 1.0f,
        .flight_hip_limit = 5.0f,
        .enable_land = 0U,
    },
};

static const ClimbProfile_t ClimbProfilesSentry[CLIMB_ACT_MAX] = {
    [CLIMB_ACT_DEBUG] = {
        .crawl_vel = 1.5f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 40U,
        .crossover_ticks = 10U,
        .fall2normal_ticks = 40U,
        .action_wait_ticks = 30U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.31f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_20CM_SINGLE] = {
        .crawl_vel = 0.0f,
        .trigger_pitch_deg = 5.5f,
      .trigger_arm_ticks = 0U,//两次上台阶才有用
        .crossover_ticks = 10U,
        .fall2normal_ticks = 30U,
        .action_wait_ticks = 10U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.31f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_20CM_DOUBLE] = {
        .crawl_vel = 1.30f,
        .trigger_pitch_deg = 4.5f,
        .trigger_arm_ticks = 40U,
        .crossover_ticks = 10U,
        .fall2normal_ticks = 70U,
        .action_wait_ticks = 30U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.32f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_15CM] = {
        .crawl_vel = 1.5f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 40U,
        .crossover_ticks = 10U,
        .fall2normal_ticks = 40U,
        .action_wait_ticks = 40U,
        .action_wait_speed = 0.3f,
        .climb_step_leg_length_m = 0.32f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_5CM] = {
        .crawl_vel = 1.5f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 20U,
        .crossover_ticks = 10U,
        .fall2normal_ticks = 40U,
        .action_wait_ticks = 20U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.31f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_SOFT_LIMIT] = {
        .crawl_vel = 0.0f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 0U,
        .crossover_ticks = 30U,
        .fall2normal_ticks = 80U,
        .action_wait_ticks = 10U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.31f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
};
static const ClimbProfile_t ClimbProfilesInfantry[CLIMB_ACT_MAX] = {
    [CLIMB_ACT_DEBUG] = {
        .crawl_vel = 0.0f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 5U,
        .crossover_ticks = 15U,
        .fall2normal_ticks = 40U,
        .action_wait_ticks = 30U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.330f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_20CM_SINGLE] = {
        .crawl_vel = 0.0f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 5U,
        .crossover_ticks = 15U,
        .fall2normal_ticks = 40U,
        .action_wait_ticks = 30U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.330f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_20CM_DOUBLE] = {
        .crawl_vel = 1.2f,
        .trigger_pitch_deg = 6.0f,
        .trigger_arm_ticks = 50U,
        .crossover_ticks = 10U,
        .fall2normal_ticks = 70U,
        .action_wait_ticks = 20U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.330f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_15CM] = {
        .crawl_vel = 1.2f,
        .trigger_pitch_deg = 6.0f,
        .trigger_arm_ticks = 40U,
        .crossover_ticks = 10U,
        .fall2normal_ticks = 40U,
        .action_wait_ticks = 30U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.330f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_STEP_5CM] = {
        .crawl_vel = 0.0f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 5U,
        .crossover_ticks = 10U,
        .fall2normal_ticks = 40U,
        .action_wait_ticks = 30U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.25f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
    [CLIMB_ACT_SOFT_LIMIT] = {
        .crawl_vel = 0.0f,
        .trigger_pitch_deg = 5.5f,
        .trigger_arm_ticks = 5U,
        .crossover_ticks = 30U,
        .fall2normal_ticks = 80U,
        .action_wait_ticks = 30U,
        .action_wait_speed = 0.0f,
        .climb_step_leg_length_m = 0.330f,
        .climb_leg_force = -80.0f,
        .climb_hip_torque = 0.0f,
    },
};
ClimbProfile_t ClimbProfiles[CLIMB_ACT_MAX];


extern uint8_t send_permitt;

enum {
    NAVIGATION_STATE_ERROR = 0,
    NAVIGATION_STATE_OK = 1,
    NAVIGATION_TASK_PERIOD_MS = 20,
    NAVIGATION_REC_FRAME_SIZE = 46,
    NAVIGATION_REC_SOF = 0x77,
    NAVIGATION_REC_EOF = 0x88,
    NAVIGATION_TRANS_SOF = 0x77,
    NAVIGATION_TRANS_EOF = 0x88,
    NAVIGATION_TRANS_WHOLE_FRAME_SIZE = 192,
    NAVIGATION_GIMBALMODE_MASK = 0x06,
    NAVIGATION_GIMBALMODE_DATAPROCESS_OFFSET = 1,
    NAVIGATION_GIMBALMODE_ATTACK_OUTPOST = 2,
    NAVIGATION_CHASSISMODE_MASK = 0x18,
    NAVIGATION_CHASSISMODE_DATAPROCESS_OFFSET = 3,
    NAVIGATION_CHASSISMODE_STOP = 0,
    NAVIGATION_CHASSISMODE_SPIN_HIGH = 1,
    NAVIGATION_CHASSISMODE_SPIN_LOW = 2,
    NAVIGATION_CHASSISMODE_REVOLVE_WITH_GIMBAL = 3,
    NAVIGATION_GIMBAL_CTRL_CAN_ID = 0x316,
    NAVIGATION_USB_TX_OK = 0,
    NAVIGATION_USB_TX_BUSY = 1,
    NAVIGATION_SENTRY_CMD_AVOID_ENGINEER_OFFSET = 24,
    NAVIGATION_SENTRY_CMD_AVOID_ENGINEER_MASK = 0x01,
};

#define AUTOAIM_DEG_TO_RAD                     (0.01745329251994329577f)
#define AUTOAIM_RADAR_COORD_MAX_M              (655.35f)
#define AUTOAIM_RADAR_COORD_CM_PER_M           (100.0f)

typedef struct {
    uint8_t current_mode;
    uint8_t initialized;
} unified_mode_runtime_t;

typedef struct {
    struct {
        uint8_t state;
        uint8_t last_sof;
        uint8_t last_eof;
        uint32_t last_size;
        uint64_t last_cnt;
        uint64_t cnt;
        uint64_t err_cnt;
        uint64_t callback_cnt;
        uint64_t bad_size_cnt;
        uint64_t bad_sof_cnt;
        uint64_t bad_eof_cnt;
    } rec;
    struct {
        uint8_t last_result;
        uint32_t last_size;
        uint64_t call_cnt;
        uint64_t ok_cnt;
        uint64_t busy_cnt;
        uint64_t fail_cnt;
    } trans;
} unified_navigation_monitor_t;

typedef struct __packed {
    uint8_t rec_SOF;
    uint8_t priority;
    float targetSpeed_x;
    float targetSpeed_y;
    float targetSpeed_w;
    uint8_t mode_cmd;
    uint8_t refereeSend_intention;
    uint16_t refereeSend_start_x;
    uint16_t refereeSend_start_y;
    int8_t refereeSend_delta_x[9];
    int8_t refereeSend_delta_y[9];
    int16_t shootBuff_YawDeltaAngle;
    uint8_t chassis_cmd;
    uint32_t sentry_cmd;
    uint8_t rec_EOF;
} unified_navigation_rec_t;

typedef struct __packed {
    uint8_t  sof;                                       /* = NAVIGATION_TRANS_SOF (0x77) */

    /* === 底盘自身真实状态 (来自本机里程/IMU) ============================ */
    float    chassis_real_speed_x;                      /* m/s，车头前向 */
    float    chassis_real_speed_y;                      /* m/s，预留 */
    float    chassis_real_yaw_w;                        /* rad/s，CCW+ */
    uint8_t  autoAim_unlit_outpost_candidate;           /* 0/1，不亮前哨站候选 */
    float    autoAim_base_yaw;                          /* deg，云台相对底盘 yaw */
    float    leg_length_real;                           /* m，平均腿长 */

    /* === 自瞄状态 (来自自瞄模块) ========================================= */
    uint8_t  autoAim_enemy_id;                          /* 当前锁定目标 */
    float    autoAim_enemy_x;
    float    autoAim_enemy_y;

    /* === 比赛进度 (0x0001 / 0x0101) ====================================== */
    uint8_t  refereeRec_game_type;
    uint8_t  refereeRec_game_process;
    uint16_t refereeRec_stage_remain_time;
    float refereeRec_our_hero_position_x;
    float refereeRec_our_hero_position_y;
    uint16_t refereeRec_my_HP;
    uint16_t refereeRec_my_outpost_HP;
    uint16_t refereeRec_my_base_HP;
    uint16_t refereeRec_enemy_1_robot_HP;
    uint16_t refereeRec_enemy_2_robot_HP;
    uint16_t refereeRec_enemy_3_robot_HP;
    uint16_t refereeRec_enemy_4_robot_HP;
    uint16_t refereeRec_enemy_7_robot_HP;
    uint16_t refereeRec_enemy_outpost_HP;
    uint16_t refereeRec_enemy_base_HP;
    uint32_t refereeRec_event_data;
    uint8_t refereeRec_robot_id;
    float refereeRec_x;
    float refereeRec_y;
    float refereeRec_angle;
    uint8_t refereeRec_recovery_buff;
    uint8_t refereeRec_defence_buff;
    uint8_t refereeRec_vulnerability_buff;
    uint16_t refereeRec_attack_buff;
    uint8_t refereeRec_remaining_energy;
    uint16_t refereeRec_projectile_allowance_17mm;
    uint16_t refereeRec_remaining_gold_coin;
    uint32_t refereeRec_rfid_status;
    uint32_t refereeRec_sentry_info;
    uint16_t refereeRec_sentry_info_2;
    float refereeRec_target_position_x;
    float refereeRec_target_position_y;
    uint8_t chassis_status;
    float cap_volt;
    /* === 全兵种扩展段 (74 B) ============================================= */
    /* 己方其余 4 个兵种位置 (m，来自 0x020B ext_ground_robot_pos) */
    float our_engineer_x;
    float our_engineer_y;
    float our_standard3_x;
    float our_standard3_y;
    float our_standard4_x;
    float our_standard4_y;
    /* 己方 5 兵种 HP (来自 0x0003 ext_game_robot_HP.ally_*_robot_HP) */
    uint16_t our_hp_1;          /* 英雄 */
    uint16_t our_hp_2;          /* 工程 */
    uint16_t our_hp_3;          /* 步兵 3 */
    uint16_t our_hp_4;          /* 步兵 4 */
    uint16_t our_hp_7;          /* 哨兵自身 */
    /* 敌方 5 机器人 (来自雷达 0x0301-0x0200 radar_data，单位与雷达端约定) */
    RadarRobotInfo_t enemy_robot[5]; /* 0=英雄 1=工程 2=步兵3 3=步兵4 4=哨兵 */
    /* ==================================================================== */
    /* 雷达转发的场地事件位图 (来自雷达 0x0301-0x02A0 event_info_data) */
    uint32_t radar_event_data;       /* 0x0A04 offset 4 macro status bitmap, not 0x0101 format */
    uint8_t eof;
} unified_navigation_trans_t;

typedef char navigation_rec_frame_size_must_match[
    (sizeof(unified_navigation_rec_t) == NAVIGATION_REC_FRAME_SIZE) ? 1 : -1];
typedef char navigation_trans_frame_size_must_match[
    (sizeof(unified_navigation_trans_t) == NAVIGATION_TRANS_WHOLE_FRAME_SIZE) ? 1 : -1];

typedef struct {
    RefereeTransSentryCmdInput sentry_cmd;
    RefereeTransMapDataInput map_data;
} navigation_decision_cmd_t;

unified_mode_runtime_t g_unified_mode = {
    .current_mode = INFANTRY_MODE,
    .initialized = 0U,
};
TaskHandle_t g_navigation_task_handle = NULL;
uint8_t g_navigation_usb_initialized = 0U;
unified_navigation_monitor_t g_navigation_monitor = {0};
unified_navigation_rec_t g_navigation_rec = {0};
unified_navigation_trans_t g_navigation_trans = {0};
static navigation_decision_cmd_t g_navigation_decision_cmd = {0};

static void UnifiedMode_BuzzerInfantry(void);
static void UnifiedMode_BuzzerSentry(void);
static void UnifiedMode_PlayCurrentModeTone(void);
static void UnifiedNavigationUsbInitOnce(void);
static void UnifiedNavigationTaskCreateIfNeeded(void);
static void UnifiedNavigationTask(void *argument);
static void UnifiedNavigation_ClearRec(void);
static void UnifiedNavigation_ClearTrans(void);
static void UnifiedNavigation_UpdateTrans(void);
static void UnifiedNavigation_Transmit(void);
static void UnifiedNavigation_DecodeDecisionCmd(void);
static uint8_t UnifiedNavigation_GimbalCommandAvailable(void);
static uint8_t UnifiedNavigation_GetGimbalMode(void);
static uint8_t UnifiedNavigation_GetChassisMode(void);
static uint8_t UnifiedNavigation_ChassisSpinActive(void);
static uint8_t UnifiedNavigation_AttackOutpostActive(void);

static void UnifiedMode_RequireTaskCreated(BaseType_t status, TaskHandle_t handle)
{
    if ((status != pdPASS) || (handle == NULL)) {
        configASSERT((status == pdPASS) && (handle != NULL));
        Error_Handler();
    }
}

static uint8_t action_valid_jump_id(uint8_t id)
{
    return id < (uint8_t)JUMP_ACT_MAX;
}

static uint8_t action_valid_climb_id(uint8_t id)
{
    return id < (uint8_t)CLIMB_ACT_MAX;
}

/* 动作队列：把"跳/爬"的请求排进 pClass->action_cmd，一次只跑一个动作。
   push 只排队，start 才真正投事件给状态机；start_single/combo 是常用封装。 */
void action_queue_clear(Class1 *me)
{
    if (me == NULL) {
        return;
    }
    me->queue_head = 0U;
    me->queue_tail = 0U;
    memset(me->action_queue, 0, sizeof(me->action_queue));
}

uint8_t action_queue_push(Class1 *me, ActionRoute_e route, uint8_t action_id)
{
    if (me == NULL || me->queue_tail >= ACTION_QUEUE_CAPACITY) {
        return 0U;
    }

    if ((route == ROUTE_JUMP && !action_valid_jump_id(action_id)) ||
        (route == ROUTE_CLIMB && !action_valid_climb_id(action_id))) {
        return 0U;
    }

    me->action_queue[me->queue_tail].route = (uint8_t)route;
    me->action_queue[me->queue_tail].action_id = action_id;
    me->queue_tail++;
    return 1U;
}

uint8_t action_queue_start(Class1 *me)
{
    if (me == NULL || me->queue_tail == 0U) {
        return 0U;
    }

    if (me->action_queue[0].route == ROUTE_JUMP &&
        action_valid_jump_id(me->action_queue[0].action_id)) {
        enable_land = JumpProfiles[me->action_queue[0].action_id].enable_land;
    } else {
        enable_land = 1U;
    }

    QACTIVE_POST(AO_Class1, Q_NEW(QEvt, ACTION_ENTER_SIG), NULL);
    return 1U;
}

uint8_t action_queue_start_single(ActionRoute_e route, uint8_t action_id)
{
    action_queue_clear(&Class1_inst);
    if (!action_queue_push(&Class1_inst, route, action_id)) {
        return 0U;
    }
    return action_queue_start(&Class1_inst);
}

uint8_t action_queue_start_combo(ActionCmd_t first, ActionCmd_t second)
{
    action_queue_clear(&Class1_inst);
    if (!action_queue_push(&Class1_inst, (ActionRoute_e)first.route, first.action_id)) {
        return 0U;
    }
    if (!action_queue_push(&Class1_inst, (ActionRoute_e)second.route, second.action_id)) {
        action_queue_clear(&Class1_inst);
        return 0U;
    }
    return action_queue_start(&Class1_inst);
}

const JumpProfile_t *action_get_jump_profile(const Class1 *me)
{
    uint8_t id = JUMP_ACT_DEBUG;

    if (me != NULL && action_valid_jump_id(me->action_cmd.action_id)) {
        id = me->action_cmd.action_id;
    }
    enable_land = JumpProfiles[id].enable_land;
    return &JumpProfiles[id];
}

const ClimbProfile_t *action_get_climb_profile(const Class1 *me)
{
    uint8_t id = CLIMB_ACT_DEBUG;

    if (me != NULL && action_valid_climb_id(me->action_cmd.action_id)) {
        id = me->action_cmd.action_id;
    }
    return &ClimbProfiles[id];
}

uint16_t action_get_wait_ticks(const Class1 *me)
{
    if (me != NULL && me->action_cmd.route == ROUTE_CLIMB &&
        action_valid_climb_id(me->action_cmd.action_id)) {
        return ClimbProfiles[me->action_cmd.action_id].action_wait_ticks;
    }

    if (me != NULL && me->action_cmd.route == ROUTE_JUMP &&
        action_valid_jump_id(me->action_cmd.action_id)) {
        return JumpProfiles[me->action_cmd.action_id].action_wait_ticks;
    }

    return JumpProfiles[JUMP_ACT_DEBUG].action_wait_ticks;
}

void decision_runtime_initialize(void)
{
    const ClimbProfile_t *profile_climbs = RobotProfile_IsSentry() ? ClimbProfilesSentry : ClimbProfilesInfantry;

    memcpy(ClimbProfiles, profile_climbs, sizeof(ClimbProfiles));
    smooth_filter_initialize(&Filter_InputAD, 0.01f, 0.48f);
    smooth_filter_initialize(&Filter_InputC, 0.01f, 0.48f);
    smooth_filter_initialize(&Filter_InputWS, 0.01f, 0.48f);
    smooth_filter_initialize(&Filter_InputADyaw, 0.01f, 0.48f);
    ramp_init(&Ramp_WS, 0.014f * 4, 550, -550);
    ramp_init(&Ramp_C, 0.014f * 4, 550 + 70, 0);
    ramp_init(&Ramp_ADYaw, 0.014f * 5, 360, -360);
    phase_com = -15.0f;
    rotate_exit_front_hold_start = 0U;
    rotate_exit_front_hold_active = 0U;
    RotateEnterPending = 0U;
    EffectiveSwitchR = RC_SW_UP;
    vel_request_raw = 0.0f;
    vel_limit_applied = 0.0f;
    vel_target_final = 0.0f;
    SystemState.forward = FRONT;
}

void StartRotateExitFrontFollowHold(void)
{
    rotate_exit_front_hold_start = xTaskGetTickCount();
    rotate_exit_front_hold_active = 1U;
}

static uint8_t UnifiedNavigation_GimbalCommandAvailable(void)
{
    return UnifiedMode_IsSentry() &&
        (EffectiveSwitchR == RC_SW_DOWN) &&
        (g_navigation_monitor.rec.state == NAVIGATION_STATE_OK);
}

static uint8_t UnifiedNavigation_ModeFrameAvailable(void)
{
    return g_navigation_monitor.rec.state == NAVIGATION_STATE_OK;
}

static uint8_t UnifiedNavigation_GetGimbalMode(void)
{
    if (!UnifiedNavigation_ModeFrameAvailable()) {
        return 0U;
    }

    return (uint8_t)((g_navigation_rec.mode_cmd & NAVIGATION_GIMBALMODE_MASK) >>
                     NAVIGATION_GIMBALMODE_DATAPROCESS_OFFSET);
}

static uint8_t UnifiedNavigation_GetChassisMode(void)
{
    if (!UnifiedNavigation_ModeFrameAvailable()) {
        return NAVIGATION_CHASSISMODE_STOP;
    }

    return (uint8_t)((g_navigation_rec.mode_cmd & NAVIGATION_CHASSISMODE_MASK) >>
                     NAVIGATION_CHASSISMODE_DATAPROCESS_OFFSET);
}

static uint8_t UnifiedNavigation_GetAvoidEngineerFlag(void)
{
    if (!UnifiedMode_IsSentry() || !UnifiedNavigation_ModeFrameAvailable()) {
        return 0U;
    }

    return (uint8_t)((g_navigation_rec.sentry_cmd >> NAVIGATION_SENTRY_CMD_AVOID_ENGINEER_OFFSET) &
                     NAVIGATION_SENTRY_CMD_AVOID_ENGINEER_MASK);
}

static uint8_t UnifiedNavigation_ChassisSpinActive(void)
{
    const uint8_t chassis_mode = UnifiedNavigation_GetChassisMode();

    return (chassis_mode == NAVIGATION_CHASSISMODE_SPIN_HIGH) ||
        (chassis_mode == NAVIGATION_CHASSISMODE_SPIN_LOW);
}

static uint8_t UnifiedNavigation_AttackOutpostActive(void)
{
    return UnifiedNavigation_GimbalCommandAvailable() &&
        UnifiedNavigation_GetGimbalMode() == NAVIGATION_GIMBALMODE_ATTACK_OUTPOST;
}

/* 板间通信：把底盘侧状态打包发给云台板（hfdcan3）。
   帧内容见 docs/board_comm.md：
     0x100 遥控 pitch/yaw + PCKey + state_info
     0x314 发射初速（仅允许发射时发）
     0x315 17 mm 热量与冷却
     0x316 导航云台模式 + 打前哨标记 + yaw 差角
   每拍都发，所以不要在这里做耗时操作或阻塞等待。 */
void BoardComm_InfoUpdate(void)
{
    uint8_t buffer[8];
    uint8_t x_buffer[8];
    uint8_t heat_buffer[8];
    uint8_t gimbal_nav_buffer[8] = {0};
    const uint8_t nav_gimbal_mode = UnifiedNavigation_GetGimbalMode();
    const uint8_t nav_chassis_mode = UnifiedNavigation_GetChassisMode();
    const uint8_t nav_spin_active = UnifiedNavigation_ChassisSpinActive();
    const uint8_t nav_avoid_engineer_flag = UnifiedNavigation_GetAvoidEngineerFlag();
    const int16_t nav_buff_yaw_diff_angle = g_navigation_rec.shootBuff_YawDeltaAngle;
    const uint8_t attack_outpost_active =
        (!nav_spin_active) &&
        UnifiedNavigation_AttackOutpostActive() &&
        (nav_buff_yaw_diff_angle != 0);
    const int16_t buff_yaw_diff_angle =
        attack_outpost_active ? nav_buff_yaw_diff_angle : 0;

    if (StateMachine.SW_R == RC_SW_DOWN) {
        BoardCommSend.rc_receive_pitch = -StateMachine.mouse_y;
        BoardCommSend.rc_receive_yaw = StateMachine.mouse_x;
    } else {
        BoardCommSend.rc_receive_pitch = StateMachine.ch3;
        BoardCommSend.rc_receive_yaw = StateMachine.ch2;
    }

    memcpy(&BoardCommSend.PCKey, &StateMachine.PCKeyBoard, 2);
    memcpy(&BoardCommSend.state_info, (uint8_t *)&StateMachine + 2, 2);

    buffer[0] = (uint8_t)(BoardCommSend.rc_receive_pitch >> 8);
    buffer[1] = (uint8_t)BoardCommSend.rc_receive_pitch;
    buffer[2] = (uint8_t)(BoardCommSend.rc_receive_yaw >> 8);
    buffer[3] = (uint8_t)BoardCommSend.rc_receive_yaw;
    buffer[4] = (uint8_t)(BoardCommSend.PCKey >> 8);
    buffer[5] = (uint8_t)BoardCommSend.PCKey;
    buffer[6] = (uint8_t)(BoardCommSend.state_info >> 8);
    buffer[7] = (uint8_t)BoardCommSend.state_info;
    fdcanx_send_data(&hfdcan3, Stdid_Board, buffer, 8);

    x_buffer[0] = (uint8_t)(send_speed >> 8);
    x_buffer[1] = (uint8_t)send_speed;
    if (send_permitt) {
        fdcanx_send_data(&hfdcan3, 0x314, x_buffer, 2);
        send_permitt = 0U;
    }

    /* 0x315 payload: [heat][heat_limit][cooling_value] */
    heat_buffer[0] = (uint8_t)(ext_power_heat_data.shooter_17mm_barrel_heat >> 8);
    heat_buffer[1] = (uint8_t)(ext_power_heat_data.shooter_17mm_barrel_heat);
    heat_buffer[2] = (uint8_t)(ext_game_robot_status.shooter_barrel_heat_limit >> 8);
    heat_buffer[3] = (uint8_t)(ext_game_robot_status.shooter_barrel_heat_limit);
    heat_buffer[4] = (uint8_t)(ext_game_robot_status.shooter_barrel_cooling_value >> 8);
    heat_buffer[5] = (uint8_t)(ext_game_robot_status.shooter_barrel_cooling_value);
    fdcanx_send_data(&hfdcan3, 0x315, heat_buffer, 6);

    gimbal_nav_buffer[0] = nav_gimbal_mode;
    gimbal_nav_buffer[1] = attack_outpost_active;
    gimbal_nav_buffer[2] = (uint8_t)(buff_yaw_diff_angle >> 8);
    gimbal_nav_buffer[3] = (uint8_t)buff_yaw_diff_angle;
    gimbal_nav_buffer[4] = nav_chassis_mode;
    gimbal_nav_buffer[5] = nav_spin_active;
    gimbal_nav_buffer[6] = nav_avoid_engineer_flag;
    fdcanx_send_data(&hfdcan3, NAVIGATION_GIMBAL_CTRL_CAN_ID, gimbal_nav_buffer, 8);
}

/* 切换腿长档位：安全锁（system_d.lock）或某些动作进行中会拒绝切换。
   档位枚举见 controller.h 的 leglength_enum_t，目标值来自机型表的 leg_length[]。 */
void SetLegLength(leglength_enum_t desire)
{
    if (system_d.leg_length_mode == desire) {
        return;
    }
    if (system_d.leg_length_mode == STAGE2 && pClass->second_stage_desire && (desire == MID || desire == SAFE)) {
        return;
    }
    system_d.leg_length_mode = desire;
    Class1_inst.Update_K = 1U;
}

float GetLegLength(void)
{
    return system_d.leg_length_d[system_d.leg_length_mode];
}

void up_adjust_start(void)
{
    uint8_t buffer[8] = {0};

    buffer[0] = pClass->over;
    fdcanx_send_data(&hfdcan3, 0x311, buffer, 8);
}

void up_adjust_end(void)
{
}

void switch_high_mid(uint8_t key)
{
    if (key == 0U) {
        return;
    }

    if (system_d.leg_length_mode == HIGH) {
        (void)action_queue_start_single(ROUTE_CLIMB, CLIMB_ACT_DEBUG);
    } else if (system_d.leg_length_mode == MID) {
        (void)action_queue_start_single(ROUTE_CLIMB, CLIMB_ACT_DEBUG);
    } else if (system_d.leg_length_mode == FLY) {
        SetLegLength(MID);
        boost_flag = 0U;
    }
}

void switch_mid_low(uint8_t key)
{
    if (key == 0U) {
        return;
    }
    if (system_d.leg_length_mode == MID) {
        SetLegLength(LOW);
    } else if (system_d.leg_length_mode == LOW) {
        SetLegLength(MID);
    }
}

void switch_mid_safe(uint8_t key)
{
    if (key == 0U) {
        return;
    }
    if (system_d.leg_length_mode == MID) {
        SetLegLength(SAFE);
    } else if (system_d.leg_length_mode == SAFE) {
        SetLegLength(MID);
    }
}

void UnifiedMode_Init(void)
{
    if (g_unified_mode.initialized != 0U) {
        return;
    }

    g_unified_mode.current_mode = RobotProfile_IsSentry() ? SENTRY_MODE : INFANTRY_MODE;
    g_unified_mode.initialized = 1U;
    UnifiedNavigation_ClearRec();
    UnifiedNavigation_ClearTrans();
    UnifiedMode_PlayCurrentModeTone();
}

void UnifiedMode_CreateBackgroundTasks(void)
{
    UnifiedMode_Init();
    if (UnifiedMode_IsSentry()) {
        UnifiedNavigationTaskCreateIfNeeded();
    }
}

void UnifiedMode_Toggle(void)
{
    UnifiedMode_Init();
    g_unified_mode.current_mode =
        (g_unified_mode.current_mode == SENTRY_MODE) ? INFANTRY_MODE : SENTRY_MODE;
    if (g_unified_mode.current_mode == SENTRY_MODE) {
        UnifiedNavigationTaskCreateIfNeeded();
    }
    UnifiedMode_PlayCurrentModeTone();
}

uint8_t UnifiedMode_GetCurrentMode(void)
{
    UnifiedMode_Init();
    return g_unified_mode.current_mode;
}

uint8_t UnifiedMode_IsSentry(void)
{
    return UnifiedMode_GetCurrentMode() == SENTRY_MODE;
}

void UnifiedMode_UsbReceiveHandler(uint8_t *buffer, uint32_t size)
{
    ++g_navigation_monitor.rec.callback_cnt;
    g_navigation_monitor.rec.last_size = size;

    if ((buffer == NULL) || (size == 0U)) {
        ++g_navigation_monitor.rec.bad_size_cnt;
        g_navigation_monitor.rec.last_sof = 0U;
        g_navigation_monitor.rec.last_eof = 0U;
        return;
    }

    g_navigation_monitor.rec.last_sof = buffer[0];
    g_navigation_monitor.rec.last_eof = buffer[size - 1U];

    if (size != NAVIGATION_REC_FRAME_SIZE) {
        ++g_navigation_monitor.rec.bad_size_cnt;
        return;
    }
    if (buffer[0] != NAVIGATION_REC_SOF) {
        ++g_navigation_monitor.rec.bad_sof_cnt;
        return;
    }
    if (buffer[NAVIGATION_REC_FRAME_SIZE - 1] != NAVIGATION_REC_EOF) {
        ++g_navigation_monitor.rec.bad_eof_cnt;
        return;
    }

    ++g_navigation_monitor.rec.cnt;
    memcpy(&g_navigation_rec, buffer, size);

    if (g_navigation_rec.targetSpeed_x != g_navigation_rec.targetSpeed_x) {
        g_navigation_rec.targetSpeed_x = 0.0f;
    }
    if (g_navigation_rec.targetSpeed_y != g_navigation_rec.targetSpeed_y) {
        g_navigation_rec.targetSpeed_y = 0.0f;
    }
    if (g_navigation_rec.targetSpeed_w != g_navigation_rec.targetSpeed_w) {
        g_navigation_rec.targetSpeed_w = 0.0f;
    }
}

void SentryNavigation_RecHandler(uint8_t *buffer, uint32_t size)
{
    UnifiedMode_UsbReceiveHandler(buffer, size);
}

void UnifiedMode_DecisionIoUpdate(void)
{
    BoardComm_InfoUpdate();
}

void UnifiedMode_ProcessNavigationState(StateRegisterTypedef *const Sm,
                                        rc_command_data_t *const cmd,
                                        rc_command_data_t *const cmd_last,
                                        uint8_t effective_switchr)
{
    static uint8_t nav_rotate_desire_last = 0U;
    static uint8_t nav_ctrl_gate_last = 0U;
    static uint8_t nav_chassis_cmd_last = NAVIGATION_CHASSISCMD_NORMAL;
    uint8_t nav_chassis_mode;
    uint8_t nav_rotate_desire;

    (void)Sm;
    (void)cmd;
    (void)cmd_last;

    if ((!UnifiedMode_IsSentry()) || (effective_switchr != RC_SW_DOWN)) {
        nav_rotate_desire_last = (pClass->chassis_mode == CHASSIS_ROTATE) ? 1U : 0U;
        nav_ctrl_gate_last = 0U;
        nav_chassis_cmd_last = NAVIGATION_CHASSISCMD_NORMAL;
        return;
    }

    nav_chassis_mode =
        (uint8_t)((g_navigation_rec.mode_cmd & NAVIGATION_CHASSISMODE_MASK) >>
                  NAVIGATION_CHASSISMODE_DATAPROCESS_OFFSET);
    nav_rotate_desire =
        (nav_chassis_mode == NAVIGATION_CHASSISMODE_SPIN_HIGH) ||
        (nav_chassis_mode == NAVIGATION_CHASSISMODE_SPIN_LOW) ||
        (nav_chassis_mode == NAVIGATION_CHASSISMODE_REVOLVE_WITH_GIMBAL);

    if (nav_ctrl_gate_last == 0U) {
        nav_rotate_desire_last = (pClass->chassis_mode == CHASSIS_ROTATE) ? 1U : 0U;
    }

    if (pClass->chassis_mode == CHASSIS_NORMAL) {
        if ((pClass->single_stage_desire == 0U) &&
            (g_navigation_rec.chassis_cmd == NAVIGATION_CHASSISCMD_SINGLE_STAGE) &&
            (nav_chassis_cmd_last != NAVIGATION_CHASSISCMD_SINGLE_STAGE)) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, SINGLE_STAGE_SIG), NULL);
        } else if ((pClass->single_stage_desire == 0U) &&
                   (g_navigation_rec.chassis_cmd == NAVIGATION_CHASSISMODE_MINI_STAGE) &&
                   (nav_chassis_cmd_last != NAVIGATION_CHASSISMODE_MINI_STAGE)) {
            if (pClass->climb_step_desire == 1U) {
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, ROUTE_CLIMB_SIG), NULL);
            } else {
                (void)action_queue_start_single(ROUTE_CLIMB, CLIMB_ACT_STEP_5CM);
            }
        } else if ((pClass->single_stage_desire != 0U) &&
                   (g_navigation_rec.chassis_cmd == NAVIGATION_CHASSISCMD_NORMAL) &&
                   (nav_chassis_cmd_last == NAVIGATION_CHASSISCMD_SINGLE_STAGE)) {
                    if (pClass->climb_step_desire == 1U) {
                     QACTIVE_POST(AO_Class1, Q_NEW(QEvt, ROUTE_CLIMB_SIG), NULL);} 
                    else {
                        (void)action_queue_start_single(ROUTE_CLIMB, CLIMB_ACT_STEP_20CM_SINGLE);
                    }
        }else if ((g_navigation_rec.chassis_cmd == NAVIGATION_CHASSISCMD_DOUBLE_STAGE) &&
            (nav_chassis_cmd_last != NAVIGATION_CHASSISCMD_DOUBLE_STAGE)) {
            ActionCmd_t first = {(uint8_t)ROUTE_CLIMB, (uint8_t)CLIMB_ACT_STEP_20CM_DOUBLE};
            ActionCmd_t second = {(uint8_t)ROUTE_CLIMB, (uint8_t)CLIMB_ACT_STEP_15CM};
            (void)action_queue_start_combo(first, second);
        }
    }

    if (nav_rotate_desire != nav_rotate_desire_last) {
        if (nav_rotate_desire != 0U) {
            if (pClass->chassis_mode != CHASSIS_ROTATE) {
                QACTIVE_POST(AO_Class1, Q_NEW(QEvt, Switch_rotate_SIG), NULL);
            }
        } else if (pClass->chassis_mode == CHASSIS_ROTATE) {
            QACTIVE_POST(AO_Class1, Q_NEW(QEvt, Switch_rotate_SIG), NULL);
        }
    }

    nav_rotate_desire_last = nav_rotate_desire;
    nav_ctrl_gate_last = 1U;
    nav_chassis_cmd_last = g_navigation_rec.chassis_cmd;
}

uint8_t UnifiedMode_GetNavigationChassisCmd(void)
{
    if ((!UnifiedMode_IsSentry()) || (EffectiveSwitchR != RC_SW_DOWN)) {
        return NAVIGATION_CHASSISCMD_NORMAL;
    }
    return g_navigation_rec.chassis_cmd;
}

float UnifiedMode_GetNavigationTargetSpeedX(void)
{
    if ((!UnifiedMode_IsSentry()) || (EffectiveSwitchR != RC_SW_DOWN) ||
        (g_navigation_monitor.rec.state != NAVIGATION_STATE_OK)) {
        return 0.0f;
    }
    return g_navigation_rec.targetSpeed_x;
}

float UnifiedMode_GetNavigationTargetSpeedW(void)
{
    if ((!UnifiedMode_IsSentry()) || (EffectiveSwitchR != RC_SW_DOWN) ||
        (g_navigation_monitor.rec.state != NAVIGATION_STATE_OK)) {
        return 0.0f;
    }
    return g_navigation_rec.targetSpeed_w;
}

static void UnifiedMode_BuzzerInfantry(void)
{
    static const int tune[] = {L5, 35, Z0, 12, M1, 40, Z0, 12};
    int length = (int)(sizeof(tune) / sizeof(tune[0]));
    int i;

    for (i = 0; i < (length / 2); ++i) {
        buzzer_on((uint16_t)tune[2 * i], 200);
        vTaskDelay(5 * tune[2 * i + 1]);
    }
}

static void UnifiedMode_BuzzerSentry(void)
{
    static const int tune[] = {M1, 35, Z0, 12, H5, 40, Z0, 12};
    int length = (int)(sizeof(tune) / sizeof(tune[0]));
    int i;

    for (i = 0; i < (length / 2); ++i) {
        buzzer_on((uint16_t)tune[2 * i], 200);
        vTaskDelay(5 * tune[2 * i + 1]);
    }
}

static void UnifiedMode_PlayCurrentModeTone(void)
{
    if (UnifiedMode_IsSentry()) {
        Buzzer(UnifiedMode_BuzzerSentry, 0U);
    } else {
        Buzzer(UnifiedMode_BuzzerInfantry, 0U);
    }
}

static void UnifiedNavigationTaskCreateIfNeeded(void)
{
    BaseType_t task_create_status;

    UnifiedNavigationUsbInitOnce();
    if (g_navigation_task_handle == NULL) {
        task_create_status =
            xTaskCreate(UnifiedNavigationTask, "nav_bridge", 512, NULL, 6,
                        &g_navigation_task_handle);
        UnifiedMode_RequireTaskCreated(task_create_status, g_navigation_task_handle);
    }
}

static void UnifiedNavigationUsbInitOnce(void)
{
    extern void MX_USB_DEVICE_Init(void);

    if (g_navigation_usb_initialized != 0U) {
        return;
    }

    MX_USB_DEVICE_Init();
    g_navigation_usb_initialized = 1U;
}

static void UnifiedNavigationTask(void *argument)
{
    TickType_t last_wake_time = xTaskGetTickCount();

    (void)argument;
    g_navigation_monitor.rec.last_cnt = 0U;
    g_navigation_monitor.rec.cnt = 0U;
    g_navigation_monitor.rec.err_cnt = 0U;
    g_navigation_monitor.rec.state = NAVIGATION_STATE_ERROR;

    for (;;) {
        (void)runtime_task_period_sample(&RuntimeMonitor.navigation_task,
                                         &RuntimeMonitor.navigation_task_probe,
                                         0.020f);
        if (g_navigation_monitor.rec.cnt <= g_navigation_monitor.rec.last_cnt) {
            ++g_navigation_monitor.rec.err_cnt;
        } else {
            g_navigation_monitor.rec.err_cnt = 0U;
            g_navigation_monitor.rec.last_cnt = g_navigation_monitor.rec.cnt;
            g_navigation_monitor.rec.state = NAVIGATION_STATE_OK;
        }

        if (g_navigation_monitor.rec.err_cnt >= 30U) {
            g_navigation_monitor.rec.last_cnt = g_navigation_monitor.rec.cnt;
            g_navigation_monitor.rec.state = NAVIGATION_STATE_ERROR;
            UnifiedNavigation_ClearRec();
        }

        if (UnifiedMode_IsSentry()) {
            UnifiedNavigation_UpdateTrans();
            UnifiedNavigation_Transmit();
        }

        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(NAVIGATION_TASK_PERIOD_MS));
    }
}

static void UnifiedNavigation_ClearRec(void)
{
    memset(&g_navigation_rec, 0, sizeof(g_navigation_rec));
}

static void UnifiedNavigation_ClearTrans(void)
{
    memset(&g_navigation_trans, 0, sizeof(g_navigation_trans));
}

static uint8_t AutoAim_EnemyIdToRadarIndex(uint8_t enemy_id, uint8_t *index)
{
    if (index == NULL) {
        return 0U;
    }

    switch (enemy_id) {
    case 1U:
        *index = 0U;
        return 1U;
    case 2U:
        *index = 1U;
        return 1U;
    case 3U:
        *index = 2U;
        return 1U;
    case 4U:
        *index = 3U;
        return 1U;
    case 7U:
        *index = 4U;
        return 1U;
    default:
        return 0U;
    }
}

static void AutoAim_CameraToRadarLocal(float camera_x,
                                       float camera_y,
                                       float base_yaw_deg,
                                       float *radar_x,
                                       float *radar_y)
{
    const float yaw_rad = -base_yaw_deg * AUTOAIM_DEG_TO_RAD;
    const float c = cosf(yaw_rad);
    const float s = sinf(yaw_rad);

    if (radar_x == NULL || radar_y == NULL) {
        return;
    }

    /*
     * Vision target x/y is already a camera/gimbal local horizontal coordinate:
     * x forward, y left, in meters. autoAim_base_yaw is clockwise-positive, while
     * this 2D rotation matrix is CCW-positive, so theta = -autoAim_base_yaw.
     * Translation offsets are intentionally ignored for now.
     */
    *radar_x = c * camera_x - s * camera_y;
    *radar_y = s * camera_x + c * camera_y;
}

static uint8_t AutoAim_RadarLocalToField(float radar_x,
                                         float radar_y,
                                         float *field_x,
                                         float *field_y)
{
    const float heading_rad = ext_robot_pos.angle * AUTOAIM_DEG_TO_RAD;
    const float s = sinf(heading_rad);
    const float c = cosf(heading_rad);

    if (field_x == NULL || field_y == NULL) {
        return 0U;
    }

    /*
     * ext_robot_pos.angle is a referee compass heading: north is 0 deg. With
     * field x pointing right/east and field y pointing up/north, forward is
     * (sin heading, cos heading) and left is (-cos heading, sin heading).
     */
    *field_x = ext_robot_pos.x + s * radar_x - c * radar_y;
    *field_y = ext_robot_pos.y + c * radar_x + s * radar_y;
    return 1U;
}

static uint8_t AutoAim_MeterToRadarCm(float meter, uint16_t *coord_cm)
{
    float scaled;

    if (coord_cm == NULL) {
        return 0U;
    }
    if (!(meter >= 0.0f) || !(meter <= AUTOAIM_RADAR_COORD_MAX_M)) {
        return 0U;
    }

    scaled = meter * AUTOAIM_RADAR_COORD_CM_PER_M;
    if (scaled > 65535.0f) {
        return 0U;
    }

    *coord_cm = (uint16_t)(scaled + 0.5f);
    return 1U;
}

static void AutoAim_OverlayRadarEnemy(uint8_t enemy_id, float field_x, float field_y)
{
    uint8_t radar_index;
    uint16_t field_x_cm;
    uint16_t field_y_cm;

    if (!AutoAim_EnemyIdToRadarIndex(enemy_id, &radar_index)) {
        return;
    }
    if (!AutoAim_MeterToRadarCm(field_x, &field_x_cm)
        || !AutoAim_MeterToRadarCm(field_y, &field_y_cm)) {
        return;
    }

    g_navigation_trans.enemy_robot[radar_index].position_x = field_x_cm;
    g_navigation_trans.enemy_robot[radar_index].position_y = field_y_cm;
}

static void UnifiedNavigation_UpdateTrans(void)
{
    AutoAimTargetInfo autoaim_target;
    GimbalPoseInfo gimbal_pose;
    const uint32_t now_tick = xTaskGetTickCount();
    const uint8_t autoaim_target_fresh =
        AutoAimTargetInfo_GetSnapshot(&autoaim_target, now_tick);
    const uint8_t gimbal_pose_fresh =
        GimbalPoseInfo_GetSnapshot(&gimbal_pose, now_tick);
    float autoaim_radar_x = 0.0f;
    float autoaim_radar_y = 0.0f;
    float autoaim_field_x = 0.0f;
    float autoaim_field_y = 0.0f;
    uint8_t autoaim_field_valid = 0U;

    g_navigation_trans.sof = NAVIGATION_TRANS_SOF;
    g_navigation_trans.autoAim_unlit_outpost_candidate = radar_outpost_alive;
    g_navigation_trans.autoAim_base_yaw = gimbal_pose_fresh ? gimbal_pose.yaw : 0.0f;
    if (autoaim_target_fresh) {
        AutoAim_CameraToRadarLocal(autoaim_target.enemy_x,
                                   autoaim_target.enemy_y,
                                   g_navigation_trans.autoAim_base_yaw,
                                   &autoaim_radar_x,
                                   &autoaim_radar_y);
        autoaim_field_valid =
            AutoAim_RadarLocalToField(autoaim_radar_x, autoaim_radar_y,
                                      &autoaim_field_x, &autoaim_field_y);
    }
    g_navigation_trans.chassis_real_speed_x = estimateData.motor.wheel_speed;
    g_navigation_trans.chassis_real_speed_y = 0.0f;
    g_navigation_trans.chassis_real_yaw_w = estimateData.imu.yaw_w;
    g_navigation_trans.leg_length_real = (Planar5Rod[LEFT].L0 + Planar5Rod[RIGHT].L0) / 2.0f;
    g_navigation_trans.autoAim_enemy_id = autoaim_target_fresh ? autoaim_target.enemy_id : 0U;
    g_navigation_trans.autoAim_enemy_x = autoaim_target_fresh ? autoaim_radar_x : 0.0f;
    g_navigation_trans.autoAim_enemy_y = autoaim_target_fresh ? autoaim_radar_y : 0.0f;
    g_navigation_trans.chassis_status = 0U;
    g_navigation_trans.refereeRec_game_type = ext_game_status.game_type;
    g_navigation_trans.refereeRec_game_process = ext_game_status.game_progress;
    g_navigation_trans.refereeRec_stage_remain_time = ext_game_status.stage_remain_time;
    g_navigation_trans.refereeRec_our_hero_position_x = ext_ground_robot_pos.hero_x;
    g_navigation_trans.refereeRec_our_hero_position_y = ext_ground_robot_pos.hero_y;
    g_navigation_trans.refereeRec_my_outpost_HP = ext_game_robot_HP.ally_outpost_HP;
    g_navigation_trans.refereeRec_my_base_HP = ext_game_robot_HP.ally_base_HP;
    g_navigation_trans.refereeRec_enemy_1_robot_HP = 0U;
    g_navigation_trans.refereeRec_enemy_2_robot_HP = 0U;
    g_navigation_trans.refereeRec_enemy_3_robot_HP = 0U;
    g_navigation_trans.refereeRec_enemy_4_robot_HP = 0U;
    g_navigation_trans.refereeRec_enemy_7_robot_HP = 0U;
    g_navigation_trans.refereeRec_enemy_outpost_HP = 0U;
    g_navigation_trans.refereeRec_enemy_base_HP = 0U;
    g_navigation_trans.refereeRec_event_data = ext_event_data.event_data;
    g_navigation_trans.refereeRec_robot_id = ext_game_robot_status.robot_id;
    g_navigation_trans.refereeRec_my_HP = ext_game_robot_status.current_HP;
    g_navigation_trans.refereeRec_x = ext_robot_pos.x;
    g_navigation_trans.refereeRec_y = ext_robot_pos.y;
    g_navigation_trans.refereeRec_angle = ext_robot_pos.angle;
    g_navigation_trans.refereeRec_recovery_buff = ext_buff.recovery_buff;
    g_navigation_trans.refereeRec_defence_buff = ext_buff.defence_buff;
    g_navigation_trans.refereeRec_vulnerability_buff = ext_buff.vulnerability_buff;
    g_navigation_trans.refereeRec_attack_buff = ext_buff.attack_buff;
    g_navigation_trans.refereeRec_remaining_energy = ext_buff.remaining_energy;
    g_navigation_trans.refereeRec_projectile_allowance_17mm =
        ext_projectile_allowance.projectile_allowance_17mm;
    g_navigation_trans.refereeRec_remaining_gold_coin =
        ext_projectile_allowance.remaining_gold_coin;
    g_navigation_trans.refereeRec_rfid_status = ext_rfid_status.rfid_status;
    g_navigation_trans.refereeRec_sentry_info = ext_sentry_info.sentry_info;
    g_navigation_trans.refereeRec_sentry_info_2 = ext_sentry_info.sentry_info_2;
    g_navigation_trans.refereeRec_target_position_x = ext_map_command.target_position_x;
    g_navigation_trans.refereeRec_target_position_y = ext_map_command.target_position_y;
    g_navigation_trans.cap_volt = pSuperCap->cap_volt;

    /* === 全兵种扩展段 ================================================== */
    /* 己方其余 4 个兵种位置 (0x020B) */
    g_navigation_trans.our_engineer_x  = ext_ground_robot_pos.engineer_x;
    g_navigation_trans.our_engineer_y  = ext_ground_robot_pos.engineer_y;
    g_navigation_trans.our_standard3_x = ext_ground_robot_pos.standard_3_x;
    g_navigation_trans.our_standard3_y = ext_ground_robot_pos.standard_3_y;
    g_navigation_trans.our_standard4_x = ext_ground_robot_pos.standard_4_x;
    g_navigation_trans.our_standard4_y = ext_ground_robot_pos.standard_4_y;
    /* 己方 5 兵种 HP (0x0003) */
    g_navigation_trans.our_hp_1 = ext_game_robot_HP.ally_1_robot_HP;
    g_navigation_trans.our_hp_2 = ext_game_robot_HP.ally_2_robot_HP;
    g_navigation_trans.our_hp_3 = ext_game_robot_HP.ally_3_robot_HP;
    g_navigation_trans.our_hp_4 = ext_game_robot_HP.ally_4_robot_HP;
    g_navigation_trans.our_hp_7 = ext_game_robot_HP.ally_7_robot_HP;
    /* 敌方 5 机器人 (雷达 0x0301-0x0200) */
    memcpy(g_navigation_trans.enemy_robot, radar_data.robot,
           sizeof(g_navigation_trans.enemy_robot));
    if (autoaim_target_fresh && autoaim_field_valid) {
        AutoAim_OverlayRadarEnemy(autoaim_target.enemy_id, autoaim_field_x, autoaim_field_y);
    }
    /* 雷达场地事件位图 (雷达 0x0301-0x02A0) */
    g_navigation_trans.radar_event_data = event_info_data.event.raw;
    /* ==================================================================== */

    g_navigation_trans.eof = NAVIGATION_TRANS_EOF;
}

static void UnifiedNavigation_Transmit(void)
{
    uint8_t result = CDC_Transmit_HS((uint8_t *)&g_navigation_trans, NAVIGATION_TRANS_WHOLE_FRAME_SIZE);

    ++g_navigation_monitor.trans.call_cnt;
    g_navigation_monitor.trans.last_result = result;
    g_navigation_monitor.trans.last_size = NAVIGATION_TRANS_WHOLE_FRAME_SIZE;

    if (result == NAVIGATION_USB_TX_OK) {
        ++g_navigation_monitor.trans.ok_cnt;
    } else if (result == NAVIGATION_USB_TX_BUSY) {
        ++g_navigation_monitor.trans.busy_cnt;
    } else {
        ++g_navigation_monitor.trans.fail_cnt;
    }
}

static void UnifiedNavigation_DecodeDecisionCmd(void)
{
    uint8_t mode_cmd = g_navigation_rec.mode_cmd;
    uint32_t sentry_cmd = g_navigation_rec.sentry_cmd;

    (void)mode_cmd;
    memset(&g_navigation_decision_cmd, 0, sizeof(g_navigation_decision_cmd));

    g_navigation_decision_cmd.sentry_cmd.revive_confirm =
        (uint8_t)((sentry_cmd >> REFEREETRANS_0X0120__REVIVE__OFFSET) &
                  REFEREETRANS_0X0120__REVIVE__MASK);
    g_navigation_decision_cmd.sentry_cmd.exchange_revive_confirm =
        (uint8_t)((sentry_cmd >> REFEREETRANS_0X0120__EXCHANGE_REVIVE__OFFSET) &
                  REFEREETRANS_0X0120__EXCHANGE_REVIVE__MASK);
    g_navigation_decision_cmd.sentry_cmd.bullet_exchange_num =
        (uint16_t)((sentry_cmd >> REFEREETRANS_0X0120__BULLET_EXCHANGE_NUM__OFFSET) &
                   REFEREETRANS_0X0120__BULLET_EXCHANGE_NUM__MASK);
    g_navigation_decision_cmd.sentry_cmd.bullet_exchange_request_count =
        (uint8_t)((sentry_cmd >> REFEREETRANS_0X0120__BULLET_EXCHANGE_REQUEST_COUNT__OFFSET) &
                  REFEREETRANS_0X0120__BULLET_EXCHANGE_REQUEST_COUNT__MASK);
    g_navigation_decision_cmd.sentry_cmd.blood_exchange_request_count =
        (uint8_t)((sentry_cmd >> REFEREETRANS_0X0120__BLOOD_EXCHANGE_REQUEST_COUNT__OFFSET) &
                  REFEREETRANS_0X0120__BLOOD_EXCHANGE_REQUEST_COUNT__MASK);
    g_navigation_decision_cmd.sentry_cmd.sentry_state =
        (uint8_t)((sentry_cmd >> REFEREETRANS_0X0120__SENTRY_STATE__OFFSET) &
                  REFEREETRANS_0X0120__SENTRY_STATE__MASK);
    g_navigation_decision_cmd.sentry_cmd.energy_confirm =
        (uint8_t)((sentry_cmd >> REFEREETRANS_0X0120__ENERGY_CONFIRM__OFFSET) &
                  REFEREETRANS_0X0120__ENERGY_CONFIRM__MASK);

    g_navigation_decision_cmd.map_data.intention = g_navigation_rec.refereeSend_intention;
    g_navigation_decision_cmd.map_data.start_position_x = g_navigation_rec.refereeSend_start_x;
    g_navigation_decision_cmd.map_data.start_position_y = g_navigation_rec.refereeSend_start_y;
    memcpy(g_navigation_decision_cmd.map_data.delta_x,
           g_navigation_rec.refereeSend_delta_x,
           sizeof(g_navigation_rec.refereeSend_delta_x));
    memcpy(g_navigation_decision_cmd.map_data.delta_y,
           g_navigation_rec.refereeSend_delta_y,
           sizeof(g_navigation_rec.refereeSend_delta_y));
}

/* RefereeCommTask ============================================================================*/
/**
 * @brief 裁判系统通信
 * 
 * @param pvParameters
 */
void RefereeCommTask(void *pvParameters)
{
    (void)pvParameters;
    RefereeConnection_Init();

    /*任务周期相关计算*/
    static uint32_t last_tick_count, current_tick_count, this_tick_count = 0;
    static uint64_t task_counter;
    /* 轮询索引：依次转发给英雄/工程/步兵3/步兵4，4帧一轮(4*20ms=80ms/机器人) */
    static uint8_t radar_fwd_idx = 0U;
    current_tick_count = last_tick_count = xTaskGetTickCount();

    while (1)
    {
        RefereeTransSentryCmdInput sentry_cmd_input;
        RefereeTransMapDataInput map_data_input;

        UnifiedNavigation_DecodeDecisionCmd();

        sentry_cmd_input = g_navigation_decision_cmd.sentry_cmd;
        RefereeTrans_SetSentryCmdInput(&sentry_cmd_input);

        map_data_input = g_navigation_decision_cmd.map_data;
        RefereeTrans_SetMapDataInput(&map_data_input);

        /* 偶数帧：哨兵指令 + 地图数据（共占用约1.5ms @921600） */
        if ((task_counter & 1U) == 0U)
        {
            RefereeTrans_0x0301_0x0120();
            RefereeTrans_0x0307();
        }
        /* 奇数帧：雷达数据转发给下一个机器人（占用约0.6ms @921600） */
        else
        {
            /* 根据己方颜色选目标ID：红方哨兵=7，蓝方哨兵=107 */
            static const uint16_t red_targets[4]  = {0x0101U, 0x0102U, 0x0103U, 0x0104U};
            static const uint16_t blue_targets[4] = {0x0165U, 0x0166U, 0x0167U, 0x0168U};
            const uint16_t *targets =
                (ext_game_robot_status.robot_id == 107U) ? blue_targets : red_targets;

            RefereeTrans_0x0301_0x0200(targets[radar_fwd_idx]);
            radar_fwd_idx = (radar_fwd_idx + 1U) % 4U;
        }
//0512
        /*计算任务实际运行周期*/
        task_counter++;
        current_tick_count = xTaskGetTickCount();
        this_tick_count = current_tick_count - last_tick_count;
        last_tick_count = current_tick_count;

        vTaskDelayUntil(&current_tick_count, 20);
    }
}


/* End of RefereeCommTask =====================================================================*/
