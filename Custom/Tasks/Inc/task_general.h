/*
 * @file  task_general.h
 * @brief 任务层的公共基础头：数据类型、事件位、动作枚举、参数表、全局声明。
 *
 * 内容比较杂，按块看：
 *   ① 数据结构   estimate_data_t（估计层产物）、任务周期监测、CAN 运行监测
 *   ② 动作定义   JUMP/CLIMB 动作编号与参数表（JumpProfile_t / ClimbProfile_t）
 *   ③ 同步机制   事件组位定义（遥控/裁判/测距到达）
 *   ④ 索引约定   轮子与 4 个髋关节的编号
 *   ⑤ 全局声明   estimateData、任务句柄、电机对象等
 *
 * 维护约定（见 Custom/Tasks/README.md）：不要继续往这里堆新职责，
 * 模块内共享声明优先放进 task_control_internal.h / task_decision_internal.h。
 */
#ifndef _TASK_GENERAL_H_
#define _TASK_GENERAL_H_

#include <stdint.h>
#include "main.h"
#include "usart.h"
#include "config.h"

#include "freertos.h"
#include "task.h"
#include "event_groups.h"
#include "queue.h"
#include "bsp_dwt.h"

#include "def_motor.h"
#include "LK_driver.h"
#include "dm8009_drv.h"
#include "def_state.h"
#include "data_process.h"
#include "bsp_buzzer.h"
#include "judge_receive.h"
#include "Param.h"
#include "user_lib.h"
#include "Safe.h"
#include "lcd.h"
/**
 * \brief 系统状态数据结构体 
 * \note 这是估计层的唯一产物：只有 task_estimate.c 写，控制/决策/功率全部只读。
 *       注意单位不统一：imu 里 pitch/roll 是弧度、yaw 是度（历史原因），
 *       motor.joint_angle 是五连杆坐标下的关节角(rad)，wheel_speed 是 m/s。
 */
typedef struct 
{
    struct
    {
        float pitch, yaw, roll;        // 姿态角（pitch/roll 弧度，yaw 度）
        float pitch_w, yaw_w, roll_w;  // 对应角速度（pitch/roll 为 rad/s，yaw 为度/秒）
    } imu;

    struct 
    {
				uint16_t yaw_mec_angle;    // 云台 yaw 机械角（原始编码值；当前工程里疑似没有赋值点）
        float wheel_speed;             // 轮速(m/s)
        float joint_angle[4];   //髋关节电机五连杆坐标角
			  float phi1_w[2],phi2_w[2]; // 两条腿、两个髋关节的角速度(rad/s)
    } motor;

    float odometry;     //里程计  累计行进距离(m)
    float odometry_max; // 里程计上限(m)：超过就认为打滑或异常
	uint32_t DWT_count; // 上一拍采样时的 DWT 计数，用来算真实 dt
	float dt;           // 本拍实际间隔(s)
    float ins_dt;       // IMU 采样间隔(s)
} estimate_data_t;

/* 任务周期监测：expected_ms 是"应该多久跑一次"，其余是实测统计。
   偏差超过期望值 20% 就记一次 out_of_range_count，用来发现"某任务被卡住"。
   由 runtime_task_period_update() 维护，调试时在 Watch 里看 max_abs_error_ms 最直观。 */
typedef struct
{
    float expected_ms;
    float last_ms;
    float min_ms;
    float max_ms;
    float max_abs_error_ms;
    uint32_t loop_count;
    uint32_t out_of_range_count;
} task_period_monitor_t;

/* 周期测量的"探针"：只存上一次的 DWT 计数和是否已初始化，
   和上面的 monitor 配合完成"读计数器 → 算 dt → 更新统计"三步 */
typedef struct
{
    uint32_t dwt_cnt;
    uint8_t dwt_ready;
} task_period_probe_t;

/* 一路 FDCAN 的运行状态快照：FIFO 水位 + 错误计数 + 自愈次数。
   用途是"总线出事时能看出是哪一类问题"：
     bus_off / error_passive / warning 对应 CAN 总线的三种错误状态
     tx_fifo_full_count 说明发得太快（总线堵或被拔线）
     recover_count / recover_fail_count 是 MonitorTask 尝试自愈的记账 */
typedef struct
{
    uint32_t tx_fifo_capacity;
    uint32_t tx_fifo_free;
    uint32_t tx_fifo_used;
    uint32_t tx_fifo_min_free;
    uint32_t tx_ok_count;
    uint32_t tx_fail_count;
    uint32_t rx_fifo0_capacity;
    uint32_t rx_fifo0_fill;
    uint32_t rx_fifo0_free;
    uint32_t rx_fifo0_peak_fill;
    uint32_t rx_fifo1_capacity;
    uint32_t rx_fifo1_fill;
    uint32_t rx_fifo1_free;
    uint32_t rx_fifo1_peak_fill;
    uint32_t last_error_code;
    uint32_t data_last_error_code;
    uint32_t activity;
    uint32_t error_passive;
    uint32_t warning;
    uint32_t bus_off;
    uint32_t tx_error_cnt;
    uint32_t rx_error_cnt;
    uint32_t rx_error_passive;
    uint32_t tx_fifo_full_count;
    uint32_t recover_count;
    uint32_t recover_fail_count;
    uint32_t last_recover_tick;
} can_runtime_monitor_t;

/* 全局运行监测汇总：每个任务的周期统计 + 三路 CAN 的状态快照。
   定义在 task_control_core.c（或对应文件）里，任何任务都可以读它做诊断。 */
typedef struct
{
    task_period_monitor_t control_task;
    task_period_monitor_t estimate_task;
    task_period_monitor_t decision_task;
    task_period_monitor_t monitor_task;
    task_period_monitor_t receive_task;
    task_period_monitor_t ins_task;
    task_period_monitor_t ui_task;
    task_period_monitor_t buzzer_task;
    task_period_monitor_t default_task;
    task_period_monitor_t navigation_task;
    can_runtime_monitor_t fdcan1;
    can_runtime_monitor_t fdcan2;
    can_runtime_monitor_t fdcan3;
    task_period_probe_t control_task_probe;
    task_period_probe_t estimate_task_probe;
    task_period_probe_t decision_task_probe;
    task_period_probe_t monitor_task_probe;
    task_period_probe_t receive_task_probe;
    task_period_probe_t ins_task_probe;
    task_period_probe_t ui_task_probe;
    task_period_probe_t buzzer_task_probe;
    task_period_probe_t default_task_probe;
    task_period_probe_t navigation_task_probe;
} runtime_monitor_t;

/* 动作"大类"：决定这次请求是走上跳还是爬台阶，具体做哪一套由后面的 action_id 决定 */
typedef enum {
    ROUTE_NONE = 0U,
    ROUTE_JUMP = 1U,
    ROUTE_CLIMB = 2U
} ActionRoute_e;

/* 跳跃动作编号：每个编号对应 JumpProfiles[] 里的一套参数（推力、飞行腿力、落地腿长、距离窗）。
   DEBUG 是空跑用、IN_PLACE 原地起跳、REVERSE_SLOPE 反向坡、STEP_20CM/5CM 上不同高度台阶、
   TWO_STEP 连续两级、REVERSE_SLOPE_NO_DISTANCE 不限距离的反向坡。
   注意：编号是"索引"，改顺序会连带改掉参数表对应关系。 */
typedef enum {
    JUMP_ACT_DEBUG = 0U,
    JUMP_ACT_IN_PLACE = 1U,
    JUMP_ACT_REVERSE_SLOPE = 2U,
    JUMP_ACT_STEP_20CM = 3U,
    JUMP_ACT_TWO_STEP = 4U,
    JUMP_ACT_STEP_5CM = 5U,
    JUMP_ACT_REVERSE_SLOPE_NO_DISTANCE = 6U,
    JUMP_ACT_MAX
} JumpActionId_e;

/* 爬台阶动作编号，对应 ClimbProfiles[] 里的参数：
   STEP_20CM_SINGLE / DOUBLE 单/双板上 20 cm、STEP_15CM、STEP_5CM 小台阶、
   SOFT_LIMIT 是"软限位保护自动触发"的专用动作（参数单独配，见 docs/soft_limit_climb_guard.md） */
typedef enum {
    CLIMB_ACT_DEBUG = 0U,
    CLIMB_ACT_STEP_20CM_SINGLE = 1U,
    CLIMB_ACT_STEP_20CM_DOUBLE = 2U,
    CLIMB_ACT_STEP_15CM = 3U,
    CLIMB_ACT_STEP_5CM = 4U,
    CLIMB_ACT_SOFT_LIMIT = 5U,
    CLIMB_ACT_MAX
} ClimbActionId_e;

/* 动作队列里的一条：大类 + 具体编号。队列容量见下面的 ACTION_QUEUE_CAPACITY */
typedef struct {
    uint8_t route;
    uint8_t action_id;
} ActionCmd_t;

/* 跳跃参数表：一整套跳跃动作被拆成"推 → 飞 → 落"三段，每段的时长用 tick 表示（1 tick = 1 ms）。
   改这里等于改跳跃手感，务必整车重测；tick 数写 0 会让对应阶段被跳过。 */
typedef struct {
    uint16_t push_ticks;      // 蹬地阶段时长(ms)
    uint16_t flight_ticks;    // 腾空阶段时长(ms)
    uint16_t land_ticks;      // 落地缓冲阶段时长(ms)
    uint16_t action_wait_ticks;
    float action_wait_speed;
    float approach_speed;
    float approach_speed_max;
    float land_leg_length_m;
    float land_exit_leg_length_m;
    /* 距离窗：只有测距结果落在 [distance_min_mm, distance_max_mm] 内才允许触发，
       jump_limit_distance_mm 是"超过这个距离就别跳了"的上限，防止盲目起跳撞台阶 */
    uint16_t jump_limit_distance_mm;
    uint16_t distance_min_mm;
    uint16_t distance_max_mm;
    /* 出力参数：蹬地时腿使多大力(N)、腾空时腿跟多大力、腾空时髋关节的 PD 增益与力矩上限 */
    float push_leg_force;
    float flight_leg_force;
    float flight_hip_kp;
    float flight_hip_kd;
    float flight_hip_limit;
    uint8_t enable_land;
} JumpProfile_t;

/* 爬台阶参数表：比跳跃简单，主要是速度、触发姿态和几个阶段时长。
   爬台阶的动作序列由状态机（Climb_Step_Prepare → Climb_to_Stand → Action_Wait）驱动，
   这里只提供"爬多快、什么姿态算触发、腿要多长、出多大力"。 */
typedef struct {
    float crawl_vel;
    float trigger_pitch_deg;
    uint16_t trigger_arm_ticks;
    uint16_t crossover_ticks;
    uint16_t fall2normal_ticks;
    uint16_t action_wait_ticks;
    float action_wait_speed;
    float climb_step_leg_length_m;
    float climb_leg_force;
    float climb_hip_torque;
} ClimbProfile_t;

#define ACTION_QUEUE_CAPACITY 4U

extern JumpProfile_t JumpProfiles[JUMP_ACT_MAX];
extern ClimbProfile_t ClimbProfiles[CLIMB_ACT_MAX];
extern uint8_t enable_land;

static inline void runtime_task_period_update(task_period_monitor_t *monitor, float dt_s)
{
    float dt_ms;
    float abs_err;

    if (monitor == NULL || dt_s <= 0.0f) {
        return;
    }

    dt_ms = dt_s * 1000.0f;
    abs_err = dt_ms - monitor->expected_ms;
    if (abs_err < 0.0f) {
        abs_err = -abs_err;
    }

    monitor->last_ms = dt_ms;
    if (monitor->loop_count == 0U) {
        monitor->min_ms = dt_ms;
        monitor->max_ms = dt_ms;
        monitor->max_abs_error_ms = abs_err;
    } else {
        if (dt_ms < monitor->min_ms) {
            monitor->min_ms = dt_ms;
        }
        if (dt_ms > monitor->max_ms) {
            monitor->max_ms = dt_ms;
        }
        if (abs_err > monitor->max_abs_error_ms) {
            monitor->max_abs_error_ms = abs_err;
        }
    }

    if (monitor->expected_ms > 0.0f && abs_err > (monitor->expected_ms * 0.20f)) {
        monitor->out_of_range_count++;
    }
    monitor->loop_count++;
}

static inline float runtime_task_period_sample(task_period_monitor_t *monitor,
                                               task_period_probe_t *probe,
                                               float fallback_dt_s)
{
    float dt_s;

    if (monitor == NULL || probe == NULL) {
        return fallback_dt_s;
    }

    if (probe->dwt_ready == 0U) {
        probe->dwt_cnt = DWT->CYCCNT;
        probe->dwt_ready = 1U;
        dt_s = fallback_dt_s;
    } else {
        dt_s = DWT_GetDeltaT(&probe->dwt_cnt);
        if (dt_s <= 0.0f) {
            dt_s = fallback_dt_s;
        }
    }

    runtime_task_period_update(monitor, dt_s);
    return dt_s;
}


#define DEGREE_TO_RAD(degree) ((degree)*0.01745f)
/* 接收同步事件组：谁来数据了就置对应位，接收任务用 xEventGroupWaitBits 等它。
   RC = 遥控帧到达；JUDGE = 裁判帧到达；带 ERROR 的两位表示"该路超时/异常"。
   注意：状态机判断"能不能用遥控输入"看的是这些位，不是看数据内容。 */
#define EVENT_GROUP_BIT_RC          (1UL << 0UL)    //事件组RC接收位 (bit0)
#define EVENT_GROUP_BIT_JUDGE       (1UL << 1UL)    //事件组裁判系统接收位 (bit1)
#define EVENT_GROUP_BIT_RC_ERROR         (1UL << 2UL)    //事件组IMU接收位 (bit2)
#define EVENT_GROUP_BIT_REFEREE_ERROR         (1UL << 3UL)    //事件组IMU接收位 (bit3)
#define EVENT_GROUP_BIT_DISTANCE  (1UL<<4UL)  
#define EVENT_GROUP_BIT_DISTANCE_ERROR     (1UL<<5UL)
//事件组接收掩码
#define EVENT_GROUP_BITS   (EVENT_GROUP_BIT_RC | EVENT_GROUP_BIT_JUDGE | EVENT_GROUP_BIT_RC_ERROR | EVENT_GROUP_BIT_REFEREE_ERROR)

/* 关节编号约定：4 个髋电机按 左前/右前/左后/右后 排，
   这个顺序直接决定 HipMotor[] 的下标，也决定 robot_profile 里 hipmotor_offset 的顺序。
   下面的 LEFT/RIGHT/FRONT/BACK 是"逻辑方向"编号，用于腿长度/roll 补偿这种左右配对的地方；
   LEFT/RIGHT 又被五连杆数组 Planar5Rod[2] 复用（0=左腿，1=右腿）。 */
#define LF 0	//左前关节索引
#define RF 1	//右前关节索引
#define LB 2	//左后关节索引
#define RB 3	//右后关节索引

#define LEFT  0
#define RIGHT 1
#define FRONT 2
#define BACK  3
	
#define LEFT 0 //左腿五连杆索引
#define RIGHT 1 //右腿五连杆索引

//expr==0 check fail!  断言式保护：条件不成立就进 SoftWareError（记录位置 + 电机失能 + 进保护态）
//用法示例：Myassert(TaskHandle_Control != NULL);
#define Myassert(expr) ((expr) ? (void)0U : SoftWareError(__FILE__, __LINE__))
/* 任务句柄 / 队列句柄：真正的创建点在 src/qpc_init/qpc-init.c 的 QF_onStartup()，
   这里只是声明，用之前要确保任务已经建好（否则拿到的是 NULL）。 */
extern TaskHandle_t TaskHandle_Control;
extern TaskHandle_t TaskHandle_Estimate;
extern TaskHandle_t TaskHandle_Receive;
extern TaskHandle_t TaskHandle_Decision;
extern TaskHandle_t refereeCommTaskHandle;
extern QueueHandle_t QueueHandle_Buzzer;
extern StateRegisterTypedef StateMachine;		    //状态机结构体
extern system_state_t  SystemState;
extern estimate_data_t estimateData;           //测量数据结构体
extern EventGroupHandle_t receiveEventGroup;   //数据接收同步事件组
extern ChassisPose chassisPose ;
extern RM3508_Type WheelMotor[2];
extern Mit_Motor_t HipMotor[4];
extern RM6020Typedef Yaw;
extern ChassisPose chassisPose;
extern SuperCapacity const *pSuperCap;
extern runtime_monitor_t RuntimeMonitor;

extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim5;

#ifdef MONITOR
extern task_monitor_t TaskMonitor;
#endif


void task_control(void *parameters);
void task_estimate(void *parameters);
void task_receive(void *parameters);
void task_decision(void *parameters);
float GetLegLength(void);
#endif
// ---------------------- End of File ---------------------- //
