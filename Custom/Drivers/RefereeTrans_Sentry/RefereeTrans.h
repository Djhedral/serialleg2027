/**
 * @file RefereeTrans.h
 * @author TWTSec
 * @brief 裁判系统通讯(发送)
 * @version 0.1
 * @date 2025-05-22
 * 
 * @copyright Copyright (c) 2025
 * 
 */

#ifndef __REFEREETRANS_H__
#define __REFEREETRANS_H__


#include "judge_receive.h"

/* 编号 */
#define REFEREE_SERVER_ID 0x8080
#define JUDGE_UART huart1

/* 帧头 */
#define REFEREE_TRANS_FRAME_HEADER_SIZE 7 // 5+2
#define REFEREE_TRANS_SOF 0xA5

/* 0x0301 */
/* 子内容0x0120 哨兵自主决策指令 */
// bit 0：哨兵机器人是否确认复活
#define REFEREETRANS_0X0120__REVIVE__MASK      (0x01U)
#define REFEREETRANS_0X0120__REVIVE__OFFSET     0
#define REFEREETRANS_0X0120__REVIVE__NOT_REVIVE 0
#define REFEREETRANS_0X0120__REVIVE__REVIVE     1
// bit 1：哨兵机器人是否确认兑换立即复活
#define REFEREETRANS_0X0120__EXCHANGE_REVIVE__MASK      (0x01U)
#define REFEREETRANS_0X0120__EXCHANGE_REVIVE__OFFSET     1
#define REFEREETRANS_0X0120__EXCHANGE_REVIVE__NOT_REVIVE 0
#define REFEREETRANS_0X0120__EXCHANGE_REVIVE__REVIVE     1
// bit 2-12：哨兵将要兑换的发弹量值
#define REFEREETRANS_0X0120__BULLET_EXCHANGE_NUM__MASK  (0x7FFU)
#define REFEREETRANS_0X0120__BULLET_EXCHANGE_NUM__OFFSET 2
// bit 13-16：哨兵远程兑换发弹量的请求次数
#define REFEREETRANS_0X0120__BULLET_EXCHANGE_REQUEST_COUNT__MASK  (0x0FU)
#define REFEREETRANS_0X0120__BULLET_EXCHANGE_REQUEST_COUNT__OFFSET 13
// bit 17-20：哨兵远程兑换血量的请求次数
#define REFEREETRANS_0X0120__BLOOD_EXCHANGE_REQUEST_COUNT__MASK  (0x0FU)
#define REFEREETRANS_0X0120__BLOOD_EXCHANGE_REQUEST_COUNT__OFFSET 17
// bit 21-22：哨兵修改当前姿态指令
#define REFEREETRANS_0X0120__SENTRY_STATE__MASK (0x03U)
#define REFEREETRANS_0X0120__SENTRY_STATE__OFFSET 21
#define REFEREETRANS_0X0120__SENTRY_STATE__ATTACK 1
#define REFEREETRANS_0X0120__SENTRY_STATE__DEFEND 2
#define REFEREETRANS_0X0120__SENTRY_STATE__MOVE   3
// bit 23：哨兵机器人是否确认使能量机关进入正在激活状态
#define REFEREETRANS_0X0120__ENERGY_CONFIRM__MASK (0x01U)
#define REFEREETRANS_0X0120__ENERGY_CONFIRM__OFFSET 23


/**
 * @brief 裁判发送帧头(包含cmd_id)
 * 
 */
typedef struct
{
    uint8_t sof;
    uint16_t data_length;
    uint8_t seq;
    uint8_t crc8;

    uint16_t cmd_id;

} __packed RefereeTrans_Header;

/**
 * @brief 裁判发送帧尾(CRC16)
 * 
 */
typedef uint16_t RefereeTrans_Tail;

/**
 * @brief 0x0301->0x0120
 * 
 */
typedef struct
{
    RefereeTrans_Header Header;

    uint16_t data_cmd_id;
    uint16_t sender_id;
    uint16_t receiver_id;

    uint32_t sentry_cmd;
    
    RefereeTrans_Tail crc16;

} __packed RefereeTransData_0x0301_0x0120;

typedef struct
{
    RefereeTrans_Header header;

    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
    uint16_t sender_id;

    RefereeTrans_Tail crc16;

} __packed RefereeTransData_0x0307;

typedef struct
{
    RefereeTrans_Header header;

    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30];

    RefereeTrans_Tail crc16;

} __packed RefereeTransData_0x0308;

/**
 * @brief 0x0301->0x0200 雷达自定义数据转发帧
 * data_length = 2+2+2+sizeof(RadarData_t) = 46
 * 总帧长 = 7(Header) + 46 + 2(CRC16) = 55 bytes
 */
typedef struct
{
    RefereeTrans_Header Header;

    uint16_t data_cmd_id;   /* = RADAR_CUSTOM_CMD_ID (0x0200) */
    uint16_t sender_id;
    uint16_t receiver_id;

    RadarData_t radar_data; /* 5 robots * 8 bytes = 40 bytes  */

    RefereeTrans_Tail crc16;

} __packed RefereeTransData_0x0301_0x0200;
//0512
typedef struct
{
    uint8_t revive_confirm;
    uint8_t exchange_revive_confirm;
    uint16_t bullet_exchange_num;
    uint8_t bullet_exchange_request_count;
    uint8_t blood_exchange_request_count;
    uint8_t sentry_state;
    uint8_t energy_confirm;
} RefereeTransSentryCmdInput;

typedef struct
{
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
} RefereeTransMapDataInput;

typedef struct
{
    uint16_t id;

    uint16_t last_hp;
    uint16_t hp;

    uint8_t caiSend_Flag;
    uint8_t buyLife_Flag;

} RobotHP;

typedef struct
{
    struct
    {
        RobotHP n1;
        RobotHP n2;
        RobotHP n3;
        RobotHP n4;
        RobotHP n7;

    } Self;
    
    struct
    {
        RobotHP n1;
        RobotHP n2;
        RobotHP n3;
        RobotHP n4;
        RobotHP n7;

    } Enemy;
    
} CycleLifeMonitor;



extern CycleLifeMonitor *_cycleLifeMonitor;


extern void RefereeTrans_SetSentryCmdInput(const RefereeTransSentryCmdInput *input);
extern void RefereeTrans_SetMapDataInput(const RefereeTransMapDataInput *input);
extern void RefereeConnection_Init(void);
extern void RefereeTrans_0x0301_0x0120();
extern void RefereeTrans_0x0307();
extern void RefereeTrans_0x0308();
extern void RefereeTrans_DeathCai_0x0308(uint16_t id);
extern void RefereeTrans_EnemyBuyLife_0x0308(uint16_t id, uint8_t enemy_id);
extern void RefereeTrans_0x0301_0x0200(uint16_t receiver_id);
//0512
#endif