# 哨兵主控 ↔ 导航 通信协议

> 版本: 2026 V1.2 / 适用代码: `Custom/Tasks/Src/task_decision_support.c`, `Custom/Drivers/RefereeTrans_Sentry/*`, `Custom/Drivers/judge_rec/*`, `Custom/Tasks/Inc/task_decision.h`
> 维护: 哨兵电控

---

## 0. 概述

哨兵主控（STM32H7）和 导航主控 通过 **USB CDC HS** 全速双向通信，承担两件事：

1. **导航 → 主控（46 B）**：下发底盘速度、模式、击打补偿、哨兵决策指令、转发给裁判系统的小地图数据。
2. **主控 → 导航（192 B）**：上报底盘里程/姿态、自瞄目标、整套裁判系统状态（含己方所有兵种位置 + 己方17mm剩余弹量 + 雷达5敌方机器人位置/HP/剩余热量）。

任务实体: `UnifiedNavigationTask`，周期 **20 ms**（50 Hz）。

---

## 1. 物理层 / 链路层

| 项 | 值 |
|---|---|
| 接口 | USB CDC HS（VCP，主控侧使用 `CDC_Transmit_HS`） |
| 字节序 | **小端**（直接 memcpy struct） |
| 结构对齐 | `__packed`，无 padding |
| 周期 | 20 ms |
| 帧定界 | SOF = `0x77`，EOF = `0x88`（收发一致） |
| 接收帧长 | **46 字节**（`NAVIGATION_REC_FRAME_SIZE`） |
| 发送帧长 | **192 字节**（`NAVIGATION_TRANS_WHOLE_FRAME_SIZE`） |
| 校验 | 无（由 USB CDC 帧本身的 CRC 保证，应用层只校 SOF/EOF/长度） |

> 校验规则：长度不对、SOF 不是 `0x77`、EOF 不是 `0x88` 的帧 **整帧丢弃** 并累计错误计数。连续 30 周期（600 ms）收不到合法帧，主控会进入 `NAVIGATION_STATE_ERROR`，清零接收缓存，期间所有"导航下发"通道返回安全值（速度 0，命令 `NORMAL`）。

---

## 2. 接收帧（导航 → 主控）`unified_navigation_rec_t`，46 B

| 偏移 | 字段 | 类型 | 含义 |
|---|---|---|---|
| 0 | `rec_SOF` | uint8 | 固定 `0x77` |
| 1 | `priority` | uint8 | 预留优先级位（暂未消费） |
| 2 | `targetSpeed_x` | float32 | 底盘前进方向目标线速度，单位 m/s，正方向 = 车头前 |
| 6 | `targetSpeed_y` | float32 | 底盘侧向目标线速度，m/s（当前默认 0，预留） |
| 10 | `targetSpeed_w` | float32 | 底盘自转目标角速度，rad/s，CCW 为正 |
| 14 | `mode_cmd` | uint8 | 见 §4.1 位域定义 |
| 15 | `refereeSend_intention` | uint8 | 转发给裁判 0x0307 帧的 `intention`（路径规划意图） |
| 16 | `refereeSend_start_x` | uint16 | 0x0307 起点 X，单位 dm（裁判规则约定） |
| 18 | `refereeSend_start_y` | uint16 | 0x0307 起点 Y，单位 dm |
| 20 | `refereeSend_delta_x[9]` | int8[9] | 路径 X 增量序列（**注意：上行只有 9 个，下传 0x0307 时主控自动补 0 到 49**） |
| 29 | `refereeSend_delta_y[9]` | int8[9] | 路径 Y 增量序列，同上 |
| 38 | `shootBuff_YawDeltaAngle` / `buff_yaw_diff_angle` | int16 | 打前哨时的云台-底盘目标差角，单位 0.01°；`gimbalmode == 2` 且该值非 0 时下发给云台 yaw 目标 |
| 40 | `chassis_cmd` | uint8 | 见 §4.2 |
| 41 | `sentry_cmd` | uint32 | 哨兵自主决策指令，见 §4.3 位域 |
| 45 | `rec_EOF` | uint8 | 固定 `0x88` |

### 2.1 结构体定义（C，建议导航端直接复用）

```c
typedef struct __attribute__((packed)) {
    uint8_t  rec_SOF;          /* = 0x77 */
    uint8_t  priority;
    float    targetSpeed_x;    /* m/s */
    float    targetSpeed_y;    /* m/s（预留，可填 0） */
    float    targetSpeed_w;    /* rad/s，CCW+ */
    uint8_t  mode_cmd;         /* 见 §4.1 */
    uint8_t  refereeSend_intention;
    uint16_t refereeSend_start_x;
    uint16_t refereeSend_start_y;
    int8_t   refereeSend_delta_x[9];
    int8_t   refereeSend_delta_y[9];
    int16_t  shootBuff_YawDeltaAngle;
    uint8_t  chassis_cmd;      /* 见 §4.2 */
    uint32_t sentry_cmd;       /* 见 §4.3 */
    uint8_t  rec_EOF;          /* = 0x88 */
} unified_navigation_rec_t;    /* sizeof == 46 */
```

---

## 3. 发送帧（主控 → 导航）`unified_navigation_trans_t`，192 B

按当前代码字段顺序整理。**0–112 是基础段，113–186 是 v1.2 全兵种扩展段**（己方其余 4 兵种位置 + 己方 5 兵种 HP + 雷达 5 敌方机器人）。带 `*` 的字段当前固件已占位但尚未填实数据。

| 偏移 | 字段 | 类型 | 含义 / 来源 |
|---|---|---|---|
| 0 | `sof` | uint8 | 固定 `0x77` |
| 1 | `chassis_real_speed_x` | float32 | 实际底盘前向速度 m/s，来自 `estimateData.motor.wheel_speed` |
| 5 | `chassis_real_speed_y` | float32 | 侧向，目前恒 0 |
| 9 | `chassis_real_yaw_w` | float32 | IMU 测得 yaw 角速度 rad/s |
| 13 | `autoAim_unlit_outpost_candidate` | uint8 | `0/1`，是否发现不亮前哨站候选 |
| 14 | `autoAim_base_yaw` | float32 | 云台相对底盘 yaw，deg，顺时针为正，零位为云台朝向底盘正前方 |
| 18 | `leg_length_real` | float32 | 平均腿长 m，`(L0_left + L0_right) / 2` |
| 22 | `autoAim_enemy_id` | uint8 | 自瞄当前锁定目标 ID（参考 §5.1） |
| 23 | `autoAim_enemy_x` | float32 | 自瞄目标转换到雷达/底盘局部坐标后的 X，m（前方为正） |
| 27 | `autoAim_enemy_y` | float32 | 自瞄目标转换到雷达/底盘局部坐标后的 Y，m（左方为正） |
| 31 | `refereeRec_game_type` | uint8 | 0x0001：比赛类型 |
| 32 | `refereeRec_game_process` | uint8 | 0x0001：比赛阶段（4 = 比赛中） |
| 33 | `refereeRec_stage_remain_time` | uint16 | 阶段剩余时间 s |
| 35 | `refereeRec_our_hero_position_x` | float32 | 0x020B：己方英雄 X，m |
| 39 | `refereeRec_our_hero_position_y` | float32 | 0x020B：己方英雄 Y，m |
| 43 | `refereeRec_my_HP` | uint16 | 0x0201：本机当前血量 |
| 45 | `refereeRec_my_outpost_HP` | uint16 | 0x0003：己方前哨站血量 |
| 47 | `refereeRec_my_base_HP` | uint16 | 0x0003：己方基地血量 |
| 49 | `refereeRec_enemy_1_robot_HP` | uint16 | 当前固件恒 0 \*（敌方 HP 推荐用 §3 偏移 147 的 `enemy_robot[].hp`） |
| 51 | `refereeRec_enemy_2_robot_HP` | uint16 | 同上 \* |
| 53 | `refereeRec_enemy_3_robot_HP` | uint16 | 同上 \* |
| 55 | `refereeRec_enemy_4_robot_HP` | uint16 | 同上 \* |
| 57 | `refereeRec_enemy_7_robot_HP` | uint16 | 同上 \* |
| 59 | `refereeRec_enemy_outpost_HP` | uint16 | 当前固件恒 0 \* |
| 61 | `refereeRec_enemy_base_HP` | uint16 | 当前固件恒 0 \* |
| 63 | `refereeRec_event_data` | uint32 | 0x0101：场地事件位图，含义见裁判系统协议 v2026 |
| 67 | `refereeRec_robot_id` | uint8 | 0x0201：本机 ID（红 7 / 蓝 107） |
| 68 | `refereeRec_x` | float32 | 0x0203：本机 X，m |
| 72 | `refereeRec_y` | float32 | 0x0203：本机 Y，m |
| 76 | `refereeRec_angle` | float32 | 0x0203：本机 yaw，rad |
| 80 | `refereeRec_recovery_buff` | uint8 | 0x0204：回血加成 % |
| 81 | `refereeRec_defence_buff` | uint8 | 0x0204：防御加成 % |
| 82 | `refereeRec_vulnerability_buff` | uint8 | 0x0204：易伤加成 % |
| 83 | `refereeRec_attack_buff` | uint16 | 0x0204：攻击加成 % |
| 85 | `refereeRec_remaining_energy` | uint8 | 0x0204：剩余能量 % |
| 86 | `refereeRec_projectile_allowance_17mm` | uint16 | 0x0208：剩余 17mm 弹量 |
| 88 | `refereeRec_remaining_gold_coin` | uint16 | 0x0208：剩余金币 |
| 90 | `refereeRec_rfid_status` | uint32 | 0x0209：RFID 位图 |
| 94 | `refereeRec_sentry_info` | uint32 | 0x020D：哨兵自主信息高 32 位 |
| 98 | `refereeRec_sentry_info_2` | uint16 | 0x020D：哨兵自主信息低 16 位 |
| 100 | `refereeRec_target_position_x` | float32 | 0x0303：选手发送给哨兵的目标点 X，m |
| 104 | `refereeRec_target_position_y` | float32 | 0x0303：选手发送给哨兵的目标点 Y，m |
| 108 | `chassis_status` | uint8 | 底盘状态（预留，当前 0） |
| 109 | `cap_volt` | float32 | 超电电压 V |
| **113** | **--- 以下为 v1.2 全兵种扩展段 (74 B) ---** | | |
| 113 | `our_engineer_x` | float32 | 0x020B：己方工程 X，m |
| 117 | `our_engineer_y` | float32 | 0x020B：己方工程 Y，m |
| 121 | `our_standard3_x` | float32 | 0x020B：己方步兵 3 X，m |
| 125 | `our_standard3_y` | float32 | 0x020B：己方步兵 3 Y，m |
| 129 | `our_standard4_x` | float32 | 0x020B：己方步兵 4 X，m |
| 133 | `our_standard4_y` | float32 | 0x020B：己方步兵 4 Y，m |
| 137 | `our_hp_1` | uint16 | 0x0003：己方英雄 HP |
| 139 | `our_hp_2` | uint16 | 0x0003：己方工程 HP |
| 141 | `our_hp_3` | uint16 | 0x0003：己方步兵 3 HP |
| 143 | `our_hp_4` | uint16 | 0x0003：己方步兵 4 HP |
| 145 | `our_hp_7` | uint16 | 0x0003：己方哨兵自身 HP |
| 147 | `enemy_robot[0]` | `RadarRobotInfo_t` (8 B) | 雷达：对方英雄 (pos_x, pos_y, hp, remaining_heat_value) |
| 155 | `enemy_robot[1]` | `RadarRobotInfo_t` | 雷达：对方工程 |
| 163 | `enemy_robot[2]` | `RadarRobotInfo_t` | 雷达：对方步兵 3 |
| 171 | `enemy_robot[3]` | `RadarRobotInfo_t` | 雷达：对方步兵 4 |
| 179 | `enemy_robot[4]` | `RadarRobotInfo_t` | 雷达：对方哨兵 |
| 187 | `radar_event_data` | uint32 | 雷达转发的**对方区域**占领/交互状态位图（0x0301→0x02A0），位域见 `RadarEventProtocol.md` §3，**与 `refereeRec_event_data`（0x0101 己方格式）不同** |
| 191 | `eof` | uint8 | 固定 `0x88` |

> 静态断言已经保证 `sizeof(unified_navigation_trans_t) == 192`，**任何字段增删必须同步改 `NAVIGATION_TRANS_WHOLE_FRAME_SIZE` 常量**。
>
> `RadarRobotInfo_t` 来自 `Custom/Drivers/judge_rec/judge_receive.h`，定义见 §5.4。其 `position_x/y` 单位与雷达端约定（默认 cm），与基础段的 `refereeRec_x/y` (m) **单位不同**。
>
> 当自瞄目标帧新鲜时，主控会把相机/云台局部 `enemy_x/y` 按 `theta = -autoAim_base_yaw` 旋转到雷达/底盘局部坐标，暂不叠加平移 offset，写入 `autoAim_enemy_x/y`；`autoAim_base_yaw` 本身仍原样透传给导航。随后主控再结合 `ext_robot_pos.x/y/angle` 转为场地坐标，并覆盖对应 `enemy_robot[index].position_x/y`，HP 和弹量仍保留雷达原值。

### 3.1 结构体定义（C）

```c
typedef struct __attribute__((packed)) {
    uint8_t  sof;                                       /* = 0x77 */
    float    chassis_real_speed_x;
    float    chassis_real_speed_y;
    float    chassis_real_yaw_w;
    uint8_t  autoAim_unlit_outpost_candidate;
    float    autoAim_base_yaw;
    float    leg_length_real;
    uint8_t  autoAim_enemy_id;
    float    autoAim_enemy_x;
    float    autoAim_enemy_y;
    uint8_t  refereeRec_game_type;
    uint8_t  refereeRec_game_process;
    uint16_t refereeRec_stage_remain_time;
    float    refereeRec_our_hero_position_x;
    float    refereeRec_our_hero_position_y;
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
    uint8_t  refereeRec_robot_id;
    float    refereeRec_x;
    float    refereeRec_y;
    float    refereeRec_angle;
    uint8_t  refereeRec_recovery_buff;
    uint8_t  refereeRec_defence_buff;
    uint8_t  refereeRec_vulnerability_buff;
    uint16_t refereeRec_attack_buff;
    uint8_t  refereeRec_remaining_energy;
    uint16_t refereeRec_projectile_allowance_17mm;
    uint16_t refereeRec_remaining_gold_coin;
    uint32_t refereeRec_rfid_status;
    uint32_t refereeRec_sentry_info;
    uint16_t refereeRec_sentry_info_2;
    float    refereeRec_target_position_x;
    float    refereeRec_target_position_y;
    uint8_t  chassis_status;
    float    cap_volt;
    /* === v1.2 全兵种扩展段 (74 B) ============================= */
    float    our_engineer_x;          /* 0x020B */
    float    our_engineer_y;
    float    our_standard3_x;
    float    our_standard3_y;
    float    our_standard4_x;
    float    our_standard4_y;
    uint16_t our_hp_1;                /* 0x0003 ally_*_robot_HP */
    uint16_t our_hp_2;
    uint16_t our_hp_3;
    uint16_t our_hp_4;
    uint16_t our_hp_7;
    RadarRobotInfo_t enemy_robot[5];  /* 0x0301-0x0200 radar_data，0=英雄 1=工程 2=步兵3 3=步兵4 4=哨兵 */
    /* =========================================================== */
    uint32_t radar_event_data;       /* 0x0301-0x02A0 event_info_data */
    uint8_t  eof;                                       /* = 0x88 */
} unified_navigation_trans_t;                           /* sizeof == 192 */
```

---

## 4. 命令字段位域

### 4.1 `mode_cmd`（接收帧偏移 14，uint8）

```
bit 7 6 5 4 3 2 1 0
       └─ chassis_mode ─┘ └─ gimbalmode ─┘
              bit 4..3：底盘运动模式
                    bit 2..1：云台模式
```

| 位 | 名称 | 值 | 含义 |
|---|---|---|---|
| 2..1 | `gimbalmode`（`NAVIGATION_GIMBALMODE_MASK = 0x06`，右移 1 位后取低 2 位） | 0 | 普通模式 |
| | | 2 | 打前哨：主控将非 0 的 `shootBuff_YawDeltaAngle` 作为 `buff_yaw_diff_angle` 通过板间 CAN `0x316` 下发给云台；若该 yaw 差角为 0，或同时处于 `SPIN_HIGH` / `SPIN_LOW` 小陀螺，云台优先巡航，锁到目标后由自瞄目标接管 |
| 4..3 | `chassis_mode`（`NAVIGATION_CHASSISMODE_MASK = 0x18`，右移 3 位后取低 2 位） | 0 | `STOP` 停车 |
| | | 1 | `SPIN_HIGH` 高速小陀螺 |
| | | 2 | `SPIN_LOW` 低速小陀螺 |
| | | 3 | `REVOLVE_WITH_GIMBAL` 跟随云台 |
| 0 / 5..7 | — | — | 预留，导航置 0 |

`0x316 data[0]` 始终携带解析后的 `gimbalmode`，云台侧用它转发自瞄任务模式；`data[1]` 只表示非小陀螺且 yaw 差角非 0 时的云台 yaw 覆盖有效状态；`data[6]` 携带 `avoidengineer_flag`，供云台继续转发给自瞄。

### 4.2 `chassis_cmd`（接收帧偏移 40，uint8，离散枚举）

| 值 | 宏 | 含义 |
|---|---|---|
| 0 | `NAVIGATION_CHASSISCMD_NORMAL` | 普通行驶 |
| 1 | `NAVIGATION_CHASSISCMD_SINGLE_STAGE` | 请求单段越障 |
| 2 | `NAVIGATION_CHASSISCMD_FLY_SLOPE` | 飞坡 |
| 3 | `NAVIGATION_CHASSISCMD_DOUBLE_STAGE` | 双段越障组合 |
| 4 | `NAVIGATION_CHASSISMODE_MINI_STAGE` | 5cm 小台阶 |

> 主控只在 **跳变沿** 触发越障动作（`cmd != cmd_last`），导航需要保持 `chassis_cmd` 至少一帧后再恢复 `NORMAL`。

### 4.3 `sentry_cmd`（接收帧偏移 41，uint32 位域）

| bit | 名称 | 含义 |
|---|---|---|
| 0 | `REVIVE` | 1 = 确认复活 |
| 1 | `EXCHANGE_REVIVE` | 1 = 确认兑换立即复活 |
| 2..12 | `BULLET_EXCHANGE_NUM` (11 bit) | 兑换发弹量值 |
| 13..16 | `BULLET_EXCHANGE_REQUEST_COUNT` (4 bit) | 兑换发弹量请求次数 |
| 17..20 | `BLOOD_EXCHANGE_REQUEST_COUNT` (4 bit) | 兑换血量请求次数 |
| 21..22 | `SENTRY_STATE` (2 bit) | 1=进攻 2=防御 3=移动 |
| 23 | `ENERGY_CONFIRM` | 1 = 启动能量机关激活 |
| 24 | `AVOID_ENGINEER` | 1 = 决策要求自瞄屏蔽敌方工程目标 |
| 25..31 | — | 保留，置 0 |

bit 0..23 与裁判 0x0301→0x0120 一致，主控会按 40 ms 周期（偶数帧）转发到裁判系统。bit 24 是电控内部扩展位，只由主控消费并通过板间 CAN `0x316 data[6]` 发给云台，不进入裁判系统。

---

## 5. 数据来源对照（裁判系统 → 导航）

### 5.1 机器人 ID（与裁判协议 v2026 一致）

| 兵种 | 红方 ID | 蓝方 ID |
|---|---|---|
| 英雄 | 1 (`0x0101`) | 101 (`0x0165`) |
| 工程 | 2 (`0x0102`) | 102 (`0x0166`) |
| 步兵 3 | 3 (`0x0103`) | 103 (`0x0167`) |
| 步兵 4 | 4 (`0x0104`) | 104 (`0x0168`) |
| 哨兵 | 7 (`0x0107`) | 107 (`0x016B`) |

判断己方颜色：`ext_game_robot_status.robot_id == 7 → 红方`，`== 107 → 蓝方`。

### 5.2 己方位置（0x020B `ext_ground_robot_position_t`）

裁判系统**只对哨兵下发**该帧（1 Hz），包含 4 个兵种 x/y，全是 float、单位 m：

| 字段 | 含义 |
|---|---|
| `hero_x/y` | 英雄 |
| `engineer_x/y` | 工程 |
| `standard_3_x/y` | 步兵 3 |
| `standard_4_x/y` | 步兵 4 |

> v1.2 起，4 套坐标**全部上报**给导航：
> - 英雄 → `refereeRec_our_hero_position_x/y` (offset 34/38)
> - 工程 / 步兵 3 / 步兵 4 → `our_engineer_x/y` / `our_standard3_x/y` / `our_standard4_x/y` (offset 112–135)
>
> 哨兵自身位置走 0x0203 → `refereeRec_x/y/angle`（10 Hz）。

### 5.3 己方血量（0x0003 `ext_game_robot_HP_t`）

2026 V1.2 规则下，0x0003 **只下发己方**：

```c
uint16_t ally_1_robot_HP;   /* 英雄 */
uint16_t ally_2_robot_HP;   /* 工程 */
uint16_t ally_3_robot_HP;   /* 步兵 3 */
uint16_t ally_4_robot_HP;   /* 步兵 4 */
uint16_t reserved;
uint16_t ally_7_robot_HP;   /* 哨兵 */
uint16_t ally_outpost_HP;
uint16_t ally_base_HP;
```

> v1.2 起，`ally_1/2/3/4/7_robot_HP` 全部上报给导航，字段名 `our_hp_1/2/3/4/7`（offset 136–145）。
> **敌方血量裁判系统不再直发**，导航端请直接读上行帧偏移 146 的 `enemy_robot[i].hp`（来自 §5.4 雷达通道）。

### 5.4 雷达自定义数据（0x0301 子 ID 0x0200 `RadarData_t`）

雷达站通过 0x0301 机器人交互帧把 5 个机器人的状态发给哨兵，主控落到 `radar_data`：

```c
typedef struct {
    uint16_t position_x;        /* 单位待雷达端确认（通常为 cm 或 dm） */
    uint16_t position_y;
    uint16_t hp;
    uint16_t remaining_heat_value;
} RadarRobotInfo_t;             /* 8 B */

typedef struct {
    RadarRobotInfo_t robot[5];  /* index: 0=英雄 1=工程 2=步兵3 3=步兵4 4=哨兵 */
} RadarData_t;                  /* 40 B */
```

> 主控收到后**会按 80 ms / 目标的频率原样转发给己方步兵 1/2/3/4**（§7.3）；
> 同时已将 `RadarData_t`（5 × `RadarRobotInfo_t`）整体放入上行帧 §3 偏移 146 处（`enemy_robot[0..4]`），导航端可直接从上行帧读取敌方位置 / HP / 剩余热量，无需自行解析裁判系统串口。

---



## 6. 裁判系统转发（主控代发，仅供联调对照）

### 6.1 `RefereeCommTask` 周期

20 ms 一次，奇偶帧交替，串口 `huart7@921600`。

### 6.2 偶数帧（每 40 ms 一组）

| cmd_id | 子 ID | 长度 | 内容 | 数据源 |
|---|---|---|---|---|
| 0x0301 | 0x0120 | 19 B | 哨兵自主决策指令 | 来自接收帧 `sentry_cmd` 拆位 |
| 0x0307 | — | 114 B | 小地图标记（intention + start_x/y + delta[49] ×2） | 来自接收帧 `refereeSend_*`（注意 `delta` 主控有 49 槽位，导航只传前 9） |

### 6.3 奇数帧（每 40 ms 一次，按 4 目标轮询，每个目标 80 ms 一次）

| cmd_id | 子 ID | 长度 | 内容 | 目标 |
|---|---|---|---|---|
| 0x0301 | 0x0200 (`RADAR_CUSTOM_CMD_ID`) | 55 B | `RadarData_t` 整体 | 红：英雄 0x0101 / 工程 0x0102 / 步兵 0x0103 / 步兵 0x0104；蓝：0x0165–0x0168 |

> 哨兵作为**中继**，把雷达站给自己的 0x0200 雷达数据，分别单播转发给己方 4 个友军，每个友军 10 Hz 收到。

---

## 7. 状态机 / 错误处理

主控侧维护 `g_navigation_monitor`：

- `rec.cnt` 每收到一帧合法数据递增。
- `UnifiedNavigationTask` 每 20 ms 比对一次：`cnt` 未增 → `err_cnt++`；累计 ≥ 30 → 进入 `NAVIGATION_STATE_ERROR`，清空 `g_navigation_rec`。
- `UnifiedMode_GetNavigationTargetSpeedX / W` 在以下任一情况返回 0：
  - 非哨兵模式；
  - 遥控器右拨杆不在 DOWN（人工控制优先）；
  - `rec.state != OK`。

> **只有遥控器右拨杆在 DOWN 档时，导航下发的速度 / 越障指令才会被执行**；上拨遥控器就把控制权立刻交还给人工。

---

## 8. 联调建议

1. **握手**：导航上电 → 直接以 20 ms 周期发 SOF/EOF 合法的 46 B 帧即可，无握手；主控收到首帧后内部状态就转 `NAVIGATION_STATE_OK`。
2. **断连**：导航端如果 600 ms 内没新帧，主控会自动降级到"速度 0、命令 NORMAL"，不会失控。
3. **小地图**：导航把 `refereeSend_*` 填好后由主控代发 0x0307，不需要导航自己接裁判 UART。
4. **越障**：建议导航发送越障指令的方式为
   `chassis_cmd = SINGLE_STAGE` → 保持 1 帧 → 恢复 `NORMAL`；
   或在收到 `chassis_status` 表示已完成后再恢复。
5. **遥控器优先级**：联调阶段务必把右拨杆打到 DOWN，否则导航的 `targetSpeed_*` 会被主控屏蔽掉返回 0。

---

