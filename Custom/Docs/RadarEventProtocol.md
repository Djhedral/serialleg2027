# 雷达 → 哨兵 自定义帧协议

> 版本: 2026 V1.3 / 适用代码: `Custom/Drivers/judge_rec/judge_receive.h`, `Custom/Drivers/judge_rec/judge_receive.c`, `Custom/Tasks/Src/task_decision_support.c`
> 维护: 哨兵电控

---

## 0. 概述

雷达通过裁判系统 **0x0301 机器人交互帧** 向哨兵发送三类自定义数据：

| 子 ID | 用途 | payload 大小 |
|---|---|---|
| `0x02B0` | 对方 5 机器人位置 / HP / 剩余弹量（原 `0x0200`，2026 赛季改） | 40 B |
| `0x02A0` | 场地事件位图 + 剩余金币 | 6 B |
| `0x02C0` | 前哨站存活状态 | 1 B |

哨兵裁判接收模块在 `ROBOT_INTERACTION_DATA`（0x0301）case 内依次调用 `ParseRadarData()`、`ParseEventInfoData()`、`ParseOutpostAliveData()` 完成解析。

---

## 1. 0x02B0 — 机器人信息（原 0x0200）

### 1.1 变更说明

2026 赛季雷达将 `data_cmd_id` 从 `0x0200` 修改为 `0x02B0`，payload 格式不变。

### 1.2 payload 格式（40 B，5 × 8 B）

每个机器人占 8 字节，顺序为：英雄(1) / 工程(2) / 步兵3(3) / 步兵4(4) / 哨兵(7)：

| 偏移（单个机器人内） | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `position_x` | uint16 LE | 位置 X（单位由雷达端约定，通常 cm） |
| 2 | `position_y` | uint16 LE | 位置 Y |
| 4 | `hp` | uint16 LE | 当前血量 |
| 6 | `remaining_bullets` | uint16 LE | 剩余弹量 |

### 1.3 数据结构定义（C）

```c
/* Custom/Drivers/judge_rec/judge_receive.h */

/* 雷达 → 哨兵：机器人信息，data_cmd_id = 0x02B0 */
#define RADAR_CUSTOM_CMD_ID  0x02B0

typedef struct {
    uint16_t position_x;
    uint16_t position_y;
    uint16_t hp;
    uint16_t remaining_bullets;
} RadarRobotInfo_t;

typedef struct {
    RadarRobotInfo_t robot[5]; /* 0=英雄 1=工程 2=步兵3 3=步兵4 4=哨兵 */
} RadarData_t;

extern RadarData_t radar_data;
void ParseRadarData(void);
```

---

## 2. 0x02A0 — 场地事件信息

### 2.1 payload 格式（6 B，2026 新格式）

> **注意**：2026 赛季雷达更新了字段顺序和内容：event 位图移至头部，去掉了对方累计金币，改为 6 字节。

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `event` | uint32 LE | 场地状态宏观位图（`RadarEventField_t`，见 §3） |
| 4 | `remaining_gold` | uint16 LE | 剩余金币 |

### 2.2 数据结构定义（C）

```c
/* Custom/Drivers/judge_rec/judge_receive.h */

#define EVENT_INFO_CUSTOM_CMD_ID    0x02A0
#define EVENT_INFO_CUSTOM_DATA_SIZE (6U)

typedef struct {
    uint16_t remaining_gold;   /* bytes 4-5 */
    RadarEventField_t event;   /* bytes 0-3 */
} EventInfoData_t;

extern EventInfoData_t event_info_data;
void ParseEventInfoData(void);
```

```c
/* Custom/Drivers/judge_rec/judge_receive.c */

void ParseEventInfoData(void)
{
    if (ext_robot_interaction_data.data_cmd_id == EVENT_INFO_CUSTOM_CMD_ID)
    {
        if (robot_interaction_user_data_size >= EVENT_INFO_CUSTOM_DATA_SIZE) {
            event_info_data.event.raw =
                RefereeReadU32LE(ext_robot_interaction_data.user_data + 0U);
            event_info_data.remaining_gold =
                RefereeReadU16LE(ext_robot_interaction_data.user_data + 4U);
        } else if (robot_interaction_user_data_size >= sizeof(event_info_data.event.raw)) {
            event_info_data.event.raw =
                RefereeReadU32LE(ext_robot_interaction_data.user_data + 0U);
            event_info_data.remaining_gold = 0U;
        }
    }
}
```

---

## 3. `RadarEventField_t` 位域含义

雷达发送的是**对方区域**占领 / 场地交互状态：

| 位 | 字段名 | 含义 |
|---|---|---|
| bit 0 | `opp_supply_zone` | 对方补给区占领状态（1 = 已占领） |
| bit 1-2 | `opp_central_highland` | 对方中央高地占领状态（1 = 被对方占，2 = 被己方占） |
| bit 3 | `opp_trapezoid_highland` | 对方梯形高地占领状态（1 = 己方已占） |
| bit 4-5 | `opp_fortress_buff` | 对方堡垒增益点（0 = 未占，1 = 对方，2 = 己方，3 = 双方） |
| bit 6-7 | `opp_outpost_buff` | 对方前哨站增益点（0 = 未占，1 = 对方，2 = 己方） |
| bit 8 | `opp_base_buff` | 对方基地增益点（1 = 已占领） |
| bit 9 | `terrain_tunnel_opp_front` | 靠近对方飞坡**前**隧道交互模块卡（1 = 检测到对方机器人） |
| bit 10 | `terrain_tunnel_opp_rear` | 靠近对方飞坡**后**隧道交互模块卡 |
| bit 11 | `terrain_tunnel_ally_front` | 靠近己方飞坡**前**隧道交互模块卡 |
| bit 12 | `terrain_tunnel_ally_rear` | 靠近己方飞坡**后**隧道交互模块卡 |
| bit 13 | `terrain_highland_top` | 对方高地上部场地交互模块卡 |
| bit 14 | `terrain_ramp_rear` | 对方飞坡后部场地交互模块卡 |
| bit 15 | `terrain_road_top` | 对方公路上部场地交互模块卡 |
| bit 16-31 | `reserved` | 保留 |

### 常用访问示例

```c
/* 用具名字段访问（推荐） */
if (event_info_data.event.bits.opp_central_highland == 2) { /* 己方已占对方中央高地 */ }
if (event_info_data.event.bits.opp_base_buff)             { /* 对方基地增益点已被占 */ }

/* 需要原始值时（透传给导航等）用 .raw */
uint32_t raw = event_info_data.event.raw;
```

---

## 4. 0x02C0 — 前哨站存活状态

### 4.1 payload 格式（1 B）

| 偏移 | 字段 | 类型 | 说明 |
|---|---|---|---|
| 0 | `outpost_alive` | uint8 | 1 = 前哨站存活，0 = 已摧毁 |

### 4.2 数据结构定义（C）

```c
/* Custom/Drivers/judge_rec/judge_receive.h */

#define OUTPOST_ALIVE_CUSTOM_CMD_ID  0x02C0

extern uint8_t radar_outpost_alive; /* 1=存活，0=已摧毁 */
void ParseOutpostAliveData(void);
```

```c
/* Custom/Drivers/judge_rec/judge_receive.c */

void ParseOutpostAliveData(void)
{
    if (ext_robot_interaction_data.data_cmd_id == OUTPOST_ALIVE_CUSTOM_CMD_ID)
    {
        if (robot_interaction_user_data_size >= 1U) {
            radar_outpost_alive = ext_robot_interaction_data.user_data[0] ? 1U : 0U;
        }
    }
}
```

### 4.3 在主控 → 导航通信帧中的位置

`radar_outpost_alive` 直接复用 **`unified_navigation_trans_t`** 中已有的 `autoAim_unlit_outpost_candidate` 字段（offset 13，uint8），**不新增字段**：

| 偏移 | 字段 | 类型 | 来源 |
|---|---|---|---|
| 13 | `autoAim_unlit_outpost_candidate` | uint8 | `radar_outpost_alive`（雷达 0x02C0） |

> 原来此字段来自自瞄的 `unlit_outpost_candidate`；2026-05-18 起改为雷达数据源。
> 语义变更：1 = 前哨站**存活**（导航可考虑攻击），0 = 已摧毁。
> 导航侧字段名不变，仅数据含义由"自瞄发现不亮前哨站候选"变为"雷达确认前哨站存活"。

填充代码位于 `Custom/Tasks/Src/task_decision_support.c` → `UnifiedNavigation_UpdateTrans()`：

```c
g_navigation_trans.autoAim_unlit_outpost_candidate = radar_outpost_alive;
```

---

## 5. 在主控 → 导航通信帧中的位置（汇总）

| 偏移 | 字段 | 类型 | 来源 |
|---|---|---|---|
| 13 | `autoAim_unlit_outpost_candidate` | uint8 | `radar_outpost_alive`（雷达 0x02C0） |
| 147 | `enemy_robot[0..4]` | `RadarRobotInfo_t` × 5 | `radar_data`（雷达 0x02B0） |
| 187 | `radar_event_data` | uint32 | `event_info_data.event.raw`（雷达 0x02A0） |

---

## 6. 使用示例

```c
#include "judge_receive.h"

void MyDecisionTask(void)
{
    /* 前哨站是否存活（来自雷达 0x02C0） */
    if (radar_outpost_alive) { /* 前哨站存活，可考虑攻击 */ }

    /* 己方是否已占对方中央高地 */
    if (event_info_data.event.bits.opp_central_highland == 2) { /* ... */ }

    /* 对方基地增益点是否被占 */
    if (event_info_data.event.bits.opp_base_buff) { /* ... */ }

    /* 雷达提供的对方机器人位置 */
    uint16_t hero_x = radar_data.robot[0].position_x;
}
```

---

## 7. 注意事项

1. **发送方 ID 校验**：三个解析函数均不校验 `sender_id`，雷达异常时也会覆盖数据。如有多雷达需求，可增加 `sender_id` 白名单校验。
2. **数据时效性**：裁判系统事件帧在事件变化时触发，雷达观测后再通过 0x0301 转发，存在链路延迟。
3. **`autoAim_unlit_outpost_candidate` 语义变更**：导航侧字段名未变，但 2026-05-18 起数据来源由自瞄改为雷达 0x02C0，含义由"自瞄发现不亮前哨站候选"变为"雷达确认前哨站存活"。导航端如有依赖需同步确认。
4. **`refereeRec_enemy_outpost_HP`（offset 59）**：当前固件恒为 0，导航端请勿依赖此字段判断前哨站存活，应使用 `autoAim_unlit_outpost_candidate`（即雷达 0x02C0）。

---

## 8. 版本变更

| 日期 | 版本 | 变更 |
|---|---|---|
| 2026-05-13 | v1.0 | 初版，新增 0x02A0 接收解析 |
| 2026-05-14 | v1.1 | `EventInfoData_t.event` 改为 `RadarEventField_t` union，位域由己方 0x0101 格式更正为对方区域格式；访问方式 `.event` → `.event.raw` / `.event.bits.*` |
| 2026-05-18 | v1.2 | 对齐 0x0A04 8 字节 payload，并补充接收长度检查 |
| 2026-05-18 | v1.3 | 同步雷达端三项更新：① 0x0200 → 0x02B0（机器人信息 cmd_id）；② 0x02A0 payload 重排（event 前移，去掉 opponent_total_gold_coin，改为 6 字节）；③ 新增 0x02C0 前哨站存活解析，并将 `autoAim_unlit_outpost_candidate` 数据源由自瞄改为雷达 0x02C0 |
