/**
 * @file RefereeTrans.c
 * @author TWTSec
 * @brief 裁判系统通讯(发送)
 * @version 0.1
 * @date 2025-05-22
 * 
 * @copyright Copyright (c) 2025
 * 
 */


#include "stm32h7xx_hal.h"
#include "usart.h"
#include "string.h"
#include "FreeRTOS.h"
#include "task.h"

#include "RefereeTrans.h"


/* FrameHeader ================================================================================*/
/**
 * @brief 裁判通信帧头处理
 * 
 * @param header 
 * @param dataLength 
 * @param seq 
 * @param cmd_id 
 */
static inline void RefereeTrans_HeaderProcess(RefereeTrans_Header *header, uint16_t dataLength, uint8_t seq, uint16_t cmd_id)
{
    header->sof         = REFEREE_TRANS_SOF;
    header->data_length = dataLength;
    header->seq         = seq;
    Append_CRC8_Check_Sum((uint8_t *)header, 5);

    header->cmd_id      = cmd_id;
}

/* End of FrameHeader =========================================================================*/

/* 0x0301->0x0120 =============================================================================*/
RefereeTransData_0x0301_0x0120 refereeTransData_0x0301_0x0120;
static RefereeTransSentryCmdInput refereeTransSentryCmdInput;

/**
 * @brief 0x0301->0x0120 数据更新
 * 
 */
static inline void RefereeTrans_0x0301_0x0120_DataUpdate()
{
    refereeTransData_0x0301_0x0120.data_cmd_id = 0x0120;
    refereeTransData_0x0301_0x0120.sender_id   = ext_game_robot_status.robot_id;
    refereeTransData_0x0301_0x0120.receiver_id = REFEREE_SERVER_ID;

    refereeTransData_0x0301_0x0120.sentry_cmd = 0U;
    refereeTransData_0x0301_0x0120.sentry_cmd |=
        ((uint32_t)(refereeTransSentryCmdInput.revive_confirm & REFEREETRANS_0X0120__REVIVE__MASK)
         << REFEREETRANS_0X0120__REVIVE__OFFSET);
    refereeTransData_0x0301_0x0120.sentry_cmd |=
        ((uint32_t)(refereeTransSentryCmdInput.exchange_revive_confirm &
                    REFEREETRANS_0X0120__EXCHANGE_REVIVE__MASK)
         << REFEREETRANS_0X0120__EXCHANGE_REVIVE__OFFSET);
    refereeTransData_0x0301_0x0120.sentry_cmd |=
        ((uint32_t)(refereeTransSentryCmdInput.bullet_exchange_num &
                    REFEREETRANS_0X0120__BULLET_EXCHANGE_NUM__MASK)
         << REFEREETRANS_0X0120__BULLET_EXCHANGE_NUM__OFFSET);
    refereeTransData_0x0301_0x0120.sentry_cmd |=
        ((uint32_t)(refereeTransSentryCmdInput.bullet_exchange_request_count &
                    REFEREETRANS_0X0120__BULLET_EXCHANGE_REQUEST_COUNT__MASK)
         << REFEREETRANS_0X0120__BULLET_EXCHANGE_REQUEST_COUNT__OFFSET);
    refereeTransData_0x0301_0x0120.sentry_cmd |=
        ((uint32_t)(refereeTransSentryCmdInput.blood_exchange_request_count &
                    REFEREETRANS_0X0120__BLOOD_EXCHANGE_REQUEST_COUNT__MASK)
         << REFEREETRANS_0X0120__BLOOD_EXCHANGE_REQUEST_COUNT__OFFSET);
    refereeTransData_0x0301_0x0120.sentry_cmd |=
        ((uint32_t)(refereeTransSentryCmdInput.sentry_state & REFEREETRANS_0X0120__SENTRY_STATE__MASK)
         << REFEREETRANS_0X0120__SENTRY_STATE__OFFSET);
    refereeTransData_0x0301_0x0120.sentry_cmd |=
        ((uint32_t)(refereeTransSentryCmdInput.energy_confirm & REFEREETRANS_0X0120__ENERGY_CONFIRM__MASK)
         << REFEREETRANS_0X0120__ENERGY_CONFIRM__OFFSET);
}

/**
 * @brief 0x0301->0x0120 数据打包与发送
 * 
 */
void RefereeTrans_0x0301_0x0120()
{
    //memset(&refereeTransData_0x0301_0x0120, 0, sizeof(refereeTransData_0x0301_0x0120));
    RefereeTrans_HeaderProcess(&refereeTransData_0x0301_0x0120.Header, 10, 1, 0x0301);
    RefereeTrans_0x0301_0x0120_DataUpdate();
    Append_CRC16_Check_Sum((uint8_t *)&refereeTransData_0x0301_0x0120, 19);

    HAL_UART_Transmit_DMA(&JUDGE_UART, (uint8_t *)&refereeTransData_0x0301_0x0120, 19);
}

/* End of 0x0301->0x0120 ======================================================================*/

/* 0x0307 =====================================================================================*/
RefereeTransData_0x0307 refereeTransData_0x0307;
static RefereeTransMapDataInput refereeTransMapDataInput;

/**
 * @brief 0x0307 数据更新
 * 
 */
static inline void RefereeTrans_0x0307_DataUpdate()
{
    refereeTransData_0x0307.intention = refereeTransMapDataInput.intention;
    refereeTransData_0x0307.start_position_x = refereeTransMapDataInput.start_position_x;
    refereeTransData_0x0307.start_position_y = refereeTransMapDataInput.start_position_y;
    for (uint8_t i = 0; i < 49; ++i) {
        refereeTransData_0x0307.delta_x[i] = refereeTransMapDataInput.delta_x[i];
        refereeTransData_0x0307.delta_y[i] = refereeTransMapDataInput.delta_y[i];
    }
    refereeTransData_0x0307.sender_id = ext_game_robot_status.robot_id;
}

/**
 * @brief 0x0307 数据打包与发送
 * 
 */
void RefereeTrans_0x0307()
{
    RefereeTrans_HeaderProcess(&refereeTransData_0x0307.header, 105, 1, 0x0307);
    RefereeTrans_0x0307_DataUpdate();
    Append_CRC16_Check_Sum((uint8_t *)&refereeTransData_0x0307, 114);

    HAL_UART_Transmit_DMA(&JUDGE_UART, (uint8_t *)&refereeTransData_0x0307, 114);
}

/* End of 0x0307 ==============================================================================*/

/* 0x0308 =====================================================================================*/
// 菜就多练
const uint8_t refereeTrans_0x0308_DeathCai[8] = {0xDC, 0x83, 0x31, 0x5C, 0x1A, 0x59, 0xC3, 0x7E};
// 0~9
const uint16_t refereeTrans_0x0308_0_9[10] = {0x0030, 0x0031, 0x0032, 0x0033, 0x0034, 0x0035, 0x0036, 0x0037, 0x0038, 0x0039};

RefereeTransData_0x0308 refereeTransData_0x0308;


/**
 * @brief 0x0308 数据更新
 * 
 */
static void RefereeTrans_0x0308_DataUpdate()
{
    refereeTransData_0x0308.sender_id = ext_game_robot_status.robot_id;
    refereeTransData_0x0308.receiver_id = REFEREE_SERVER_ID;

    memset(&refereeTransData_0x0308.user_data[0], 0, 30);
}

/**
 * @brief 0x0308 数据打包与发送
 * 
 */
void RefereeTrans_0x0308()
{
    RefereeTrans_HeaderProcess(&refereeTransData_0x0308.header, 34, 0, 0x0308);
    RefereeTrans_0x0308_DataUpdate();
    Append_CRC16_Check_Sum((uint8_t *)&refereeTransData_0x0308, 43);

    HAL_UART_Transmit_DMA(&JUDGE_UART, (uint8_t *)&refereeTransData_0x0308, 43);
}




/**
 * @brief UTF-16 小端添加
 * 
 * @param p_data 
 * @param utf16_app 大端
 */
static void RefereeTrans_UTF16_LowFront_Append(uint8_t *p_data, const uint16_t utf16_app)
{
    *(p_data) = (uint8_t)utf16_app;
    *(p_data+1) = (uint8_t)(utf16_app>>8);
}

/**
 * @brief 0x0308 时间戳添加
 * 
 * @note 占用长度: 12Byte
 *       时间戳示例: 6:45->
 * 
 * @param p_start 
 */
static void RefereeTrans_0x0308_RemainingTimeUpdate(uint8_t *p_start)
{
    // 时间拆解
    uint16_t remainTime = 0;
    uint8_t minite = 0, second = 0, sec1 = 0, sec2 = 0;
    if(ext_game_status.game_progress == 4)
    {
        remainTime = ext_game_status.stage_remain_time;
        minite = remainTime / 60;
        second = remainTime % 60;
        sec1 = second / 10;
        sec2 = second % 10;
    }

    // 限幅
    if(minite > 7) minite = 7;
    if(sec1 > 9) sec1 = 9;
    if(sec2 > 9) sec2 = 9;

    RefereeTrans_UTF16_LowFront_Append(p_start, refereeTrans_0x0308_0_9[minite]); // 6
    RefereeTrans_UTF16_LowFront_Append(p_start+2, 0x003A); // :
    RefereeTrans_UTF16_LowFront_Append(p_start+4, refereeTrans_0x0308_0_9[sec1]); // 4
    RefereeTrans_UTF16_LowFront_Append(p_start+6, refereeTrans_0x0308_0_9[sec2]); // 5
    RefereeTrans_UTF16_LowFront_Append(p_start+8, 0x002D); // -
    RefereeTrans_UTF16_LowFront_Append(p_start+10, 0x003E); // >
}

/**
 * @brief 0x0308 己方死亡发送数据更新
 * 
 * @param id 
 */
static void RefereeTrans_0x0308_DeathCai_DataUpdate(uint16_t id)
{
    refereeTransData_0x0308.sender_id = ext_game_robot_status.robot_id;
    refereeTransData_0x0308.receiver_id = id;

    memset(&refereeTransData_0x0308.user_data[0], 0, 30);
    RefereeTrans_0x0308_RemainingTimeUpdate(&refereeTransData_0x0308.user_data[0]);
    memcpy(&refereeTransData_0x0308.user_data[12], refereeTrans_0x0308_DeathCai, 8);
}

/**
 * @brief 0x0308 己方死亡发送
 * 
 * @param id 
 */
void RefereeTrans_DeathCai_0x0308(uint16_t id)
{
    RefereeTrans_HeaderProcess(&refereeTransData_0x0308.header, 34, 0, 0x0308);
    RefereeTrans_0x0308_DeathCai_DataUpdate(id);
    Append_CRC16_Check_Sum((uint8_t *)&refereeTransData_0x0308, 43);

    HAL_UART_Transmit_DMA(&JUDGE_UART, (uint8_t *)&refereeTransData_0x0308, 43);
}


//#ifdef REFEREETRANS_0X0308_ENEMY_BUY_LIFE_REMIND
const uint8_t refereeTrans_0x0308_EnemyBuyLife_n1[18] = 
        {0x31, 0x00, 0xF7, 0x53, 0xF1, 0x82, 0xC4, 0x96, 0x70, 
        0x4E, 0x3B, 0x6D, 0x01, 0xFF, 0x01, 0xFF, 0x01, 0xFF};
const uint8_t refereeTrans_0x0308_EnemyBuyLife_n2[18] = 
        {0x32, 0x00, 0xF7, 0x53, 0xE5, 0x5D, 0x0B, 0x7A, 0x70, 
        0x4E, 0x3B, 0x6D, 0x01, 0xFF, 0x01, 0xFF, 0x01, 0xFF};
const uint8_t refereeTrans_0x0308_EnemyBuyLife_n3[18] = 
        {0x33, 0x00, 0xF7, 0x53, 0x65, 0x6B, 0x75, 0x51, 0x70, 
        0x4E, 0x3B, 0x6D, 0x01, 0xFF, 0x01, 0xFF, 0x01, 0xFF};
const uint8_t refereeTrans_0x0308_EnemyBuyLife_n4[18] = 
        {0x34, 0x00, 0xF7, 0x53, 0x65, 0x6B, 0x75, 0x51, 0x70, 
        0x4E, 0x3B, 0x6D, 0x01, 0xFF, 0x01, 0xFF, 0x01, 0xFF};
const uint8_t refereeTrans_0x0308_EnemyBuyLife_n7[18] = 
        {0x37, 0x00, 0xF7, 0x53, 0xE8, 0x54, 0x75, 0x51, 0x70, 
        0x4E, 0x3B, 0x6D, 0x01, 0xFF, 0x01, 0xFF, 0x01, 0xFF};
//#endif

/**
 * @brief 
 * 
 * @note 示例: 1号英雄买活！！！
 * 
 * @param id 
 * @param enemy_id 
 */
static void RefereeTrans_0x0308_EnemyBuyLife_DataUpdate(uint16_t id, uint8_t enemy_id)
{
    refereeTransData_0x0308.sender_id = ext_game_robot_status.robot_id;
    refereeTransData_0x0308.receiver_id = id;

    memset(&refereeTransData_0x0308.user_data[0], 0, 30);
    RefereeTrans_0x0308_RemainingTimeUpdate(&refereeTransData_0x0308.user_data[0]);

    switch (enemy_id)
    {
    case 1:
        memcpy(&refereeTransData_0x0308.user_data[12], refereeTrans_0x0308_EnemyBuyLife_n1, 18);
        break;

    case 2:
        memcpy(&refereeTransData_0x0308.user_data[12], refereeTrans_0x0308_EnemyBuyLife_n2, 18);
        break;

    case 3:
        memcpy(&refereeTransData_0x0308.user_data[12], refereeTrans_0x0308_EnemyBuyLife_n3, 18);
        break;

    case 4:
        memcpy(&refereeTransData_0x0308.user_data[12], refereeTrans_0x0308_EnemyBuyLife_n4, 18);
        break;

    case 7:
        memcpy(&refereeTransData_0x0308.user_data[12], refereeTrans_0x0308_EnemyBuyLife_n7, 18);
        break;
    
    default:
        break;
    }
}

void RefereeTrans_EnemyBuyLife_0x0308(uint16_t id, uint8_t enemy_id)
{
    RefereeTrans_HeaderProcess(&refereeTransData_0x0308.header, 34, 0, 0x0308);
    RefereeTrans_0x0308_EnemyBuyLife_DataUpdate(id, enemy_id);
    Append_CRC16_Check_Sum((uint8_t *)&refereeTransData_0x0308, 43);

    HAL_UART_Transmit_DMA(&JUDGE_UART, (uint8_t *)&refereeTransData_0x0308, 43);
}




/* End of 0x0308 ==============================================================================*/

/* 0x0301->0x0200 =============================================================================*/
static RefereeTransData_0x0301_0x0200 refereeTransData_0x0301_0x0200;

/**
 * @brief 将雷达自定义数据(0x0200)通过0x0301机器人交互帧转发给指定机器人
 *
 * @param receiver_id 目标机器人ID
 *        红方: 0x0101英雄 0x0102工程 0x0103步兵3 0x0104步兵4
 *        蓝方: 0x0165英雄 0x0166工程 0x0167步兵3 0x0168步兵4
 *
 * @note  data_length = 46, 总帧长 = 55 bytes
 *        发送频率上限10Hz，调用方需保证每个目标不超过此频率
 */
void RefereeTrans_0x0301_0x0200(uint16_t receiver_id)
{
    refereeTransData_0x0301_0x0200.data_cmd_id = RADAR_CUSTOM_CMD_ID;
    refereeTransData_0x0301_0x0200.sender_id   = ext_game_robot_status.robot_id;
    refereeTransData_0x0301_0x0200.receiver_id = receiver_id;

    memcpy(&refereeTransData_0x0301_0x0200.radar_data, &radar_data, sizeof(RadarData_t));

    RefereeTrans_HeaderProcess(&refereeTransData_0x0301_0x0200.Header, 46U, 1U, 0x0301U);
    Append_CRC16_Check_Sum((uint8_t *)&refereeTransData_0x0301_0x0200, 55U);

    HAL_UART_Transmit_DMA(&JUDGE_UART, (uint8_t *)&refereeTransData_0x0301_0x0200, 55U);
}

/* End of 0x0301->0x0200 ======================================================================*/
//0512
void RefereeTrans_SetSentryCmdInput(const RefereeTransSentryCmdInput *input)
{
    if (input == NULL) {
        memset(&refereeTransSentryCmdInput, 0, sizeof(refereeTransSentryCmdInput));
        return;
    }

    refereeTransSentryCmdInput = *input;
}

void RefereeTrans_SetMapDataInput(const RefereeTransMapDataInput *input)
{
    if (input == NULL) {
        memset(&refereeTransMapDataInput, 0, sizeof(refereeTransMapDataInput));
        return;
    }

    refereeTransMapDataInput = *input;
}

void RefereeConnection_Init(void)
{
    extern void RefereeRec(void);

    RefereeRec();
}


/* CycleLifeMonitor ===========================================================================*/
CycleLifeMonitor cycleLifeMonitor;
CycleLifeMonitor *_cycleLifeMonitor = &cycleLifeMonitor;

static void CycleLifeMonitor_Init();
static void CycleLifeMonitor_Update();
static void CycleLifeMonitor_Restart();

/**
 * @brief 循环生命监测
 * 
 * @param pvParameters 
 */
void CycleLifeMonitorTask(void *pvParameters)
{
    memset(&cycleLifeMonitor, 0, sizeof(cycleLifeMonitor));

    // 任务周期计算
    static uint32_t last_tick_count, current_tick_count, this_tick_count = 0;
	static uint64_t task_counter;
	//_taskMonitor->TaskFrameCounterPtr._chassis_imu_task = &task_counter;
	//_taskMonitor->TaskRunPeriodPtr._chassis_imu_task = &this_tick_count;
    current_tick_count = last_tick_count = xTaskGetTickCount();

    while (1)
    {
        CycleLifeMonitor_Init();

        if(ext_game_status.game_progress == 4)
            CycleLifeMonitor_Update();
        else
            CycleLifeMonitor_Restart();

        /*任务状态更新*/
        task_counter++;
		current_tick_count = xTaskGetTickCount();
		this_tick_count = current_tick_count - last_tick_count;
		last_tick_count = current_tick_count;

        vTaskDelayUntil(&current_tick_count, 50);
    }
}


static void CycleLifeMonitor_LifeUpdate();
static void CycleLifeMonitor_LastLifeRecord();
static void CycleLifeMonitor_EnemyBuyLifeDetect();
static void CycleLifeMonitor_SelfDeathDetect();

static void CycleLifeMonitor_Restart()
{
    cycleLifeMonitor.Enemy.n1.buyLife_Flag = 0;
    cycleLifeMonitor.Enemy.n1.hp = 200;
    cycleLifeMonitor.Enemy.n1.last_hp = 200;
    cycleLifeMonitor.Enemy.n2.buyLife_Flag = 0;
    cycleLifeMonitor.Enemy.n2.hp = 200;
    cycleLifeMonitor.Enemy.n2.last_hp = 200;
    cycleLifeMonitor.Enemy.n3.buyLife_Flag = 0;
    cycleLifeMonitor.Enemy.n3.hp = 200;
    cycleLifeMonitor.Enemy.n3.last_hp = 200;
    cycleLifeMonitor.Enemy.n4.buyLife_Flag = 0;
    cycleLifeMonitor.Enemy.n4.hp = 200;
    cycleLifeMonitor.Enemy.n4.last_hp = 200;
    cycleLifeMonitor.Enemy.n7.buyLife_Flag = 0;
    cycleLifeMonitor.Enemy.n7.hp = 200;
    cycleLifeMonitor.Enemy.n7.last_hp = 200;

    cycleLifeMonitor.Self.n1.caiSend_Flag = 0;
    cycleLifeMonitor.Self.n1.hp = 200;
    cycleLifeMonitor.Self.n1.last_hp = 200;
    cycleLifeMonitor.Self.n2.caiSend_Flag = 0;
    cycleLifeMonitor.Self.n2.hp = 200;
    cycleLifeMonitor.Self.n2.last_hp = 200;
    cycleLifeMonitor.Self.n3.caiSend_Flag = 0;
    cycleLifeMonitor.Self.n3.hp = 200;
    cycleLifeMonitor.Self.n3.last_hp = 200;
    cycleLifeMonitor.Self.n4.caiSend_Flag = 0;
    cycleLifeMonitor.Self.n4.hp = 200;
    cycleLifeMonitor.Self.n4.last_hp = 200;
    cycleLifeMonitor.Self.n7.caiSend_Flag = 0;
    cycleLifeMonitor.Self.n7.hp = 200;
    cycleLifeMonitor.Self.n7.last_hp = 200;
}

static void CycleLifeMonitor_Init()
{
    // 红方
    if(ext_game_robot_status.robot_id == 7)
    {
        cycleLifeMonitor.Self.n1.id = 0x0101;
        cycleLifeMonitor.Self.n2.id = 0x0102;
        cycleLifeMonitor.Self.n3.id = 0x0103;
        cycleLifeMonitor.Self.n4.id = 0x0104;
    }

    // 蓝方
    if(ext_game_robot_status.robot_id == 107)
    {
        cycleLifeMonitor.Self.n1.id = 0x0165;
        cycleLifeMonitor.Self.n2.id = 0x0166;
        cycleLifeMonitor.Self.n3.id = 0x0167;
        cycleLifeMonitor.Self.n4.id = 0x0168;
    }
}

static void CycleLifeMonitor_Update()
{
    CycleLifeMonitor_LifeUpdate();
    CycleLifeMonitor_EnemyBuyLifeDetect();
    CycleLifeMonitor_SelfDeathDetect();
    CycleLifeMonitor_LastLifeRecord();
}

/**
 * @brief 循环生命监测 当前生命更新
 * 
 */
static void CycleLifeMonitor_LifeUpdate()
{
    // 红方
    if(ext_game_robot_status.robot_id == 7)
    {
        cycleLifeMonitor.Self.n1.hp = ext_game_robot_HP.ally_1_robot_HP;
        cycleLifeMonitor.Self.n2.hp = ext_game_robot_HP.ally_2_robot_HP;
        cycleLifeMonitor.Self.n3.hp = ext_game_robot_HP.ally_3_robot_HP;
        cycleLifeMonitor.Self.n4.hp = ext_game_robot_HP.ally_4_robot_HP;
        cycleLifeMonitor.Self.n7.hp = ext_game_robot_HP.ally_7_robot_HP;
        cycleLifeMonitor.Enemy.n1.hp = 0U;
        cycleLifeMonitor.Enemy.n2.hp = 0U;
        cycleLifeMonitor.Enemy.n3.hp = 0U;
        cycleLifeMonitor.Enemy.n4.hp = 0U;
        cycleLifeMonitor.Enemy.n7.hp = 0U;
    }
    
    // 蓝方
    if(ext_game_robot_status.robot_id == 107)
    {
        cycleLifeMonitor.Self.n1.hp = ext_game_robot_HP.ally_1_robot_HP;
        cycleLifeMonitor.Self.n2.hp = ext_game_robot_HP.ally_2_robot_HP;
        cycleLifeMonitor.Self.n3.hp = ext_game_robot_HP.ally_3_robot_HP;
        cycleLifeMonitor.Self.n4.hp = ext_game_robot_HP.ally_4_robot_HP;
        cycleLifeMonitor.Self.n7.hp = ext_game_robot_HP.ally_7_robot_HP;

        cycleLifeMonitor.Enemy.n1.hp = 0U;
        cycleLifeMonitor.Enemy.n2.hp = 0U;
        cycleLifeMonitor.Enemy.n3.hp = 0U;
        cycleLifeMonitor.Enemy.n4.hp = 0U;
        cycleLifeMonitor.Enemy.n7.hp = 0U;
    }
}

/**
 * @brief 循环生命监测 上次生命更新
 * 
 */
static void CycleLifeMonitor_LastLifeRecord()
{
    cycleLifeMonitor.Self.n1.last_hp = _cycleLifeMonitor->Self.n1.hp;
    cycleLifeMonitor.Self.n2.last_hp = _cycleLifeMonitor->Self.n2.hp;
    cycleLifeMonitor.Self.n3.last_hp = _cycleLifeMonitor->Self.n3.hp;
    cycleLifeMonitor.Self.n4.last_hp = _cycleLifeMonitor->Self.n4.hp;
    cycleLifeMonitor.Self.n7.last_hp = _cycleLifeMonitor->Self.n7.hp;

    cycleLifeMonitor.Enemy.n1.last_hp = _cycleLifeMonitor->Enemy.n1.hp;
    cycleLifeMonitor.Enemy.n2.last_hp = _cycleLifeMonitor->Enemy.n2.hp;
    cycleLifeMonitor.Enemy.n3.last_hp = _cycleLifeMonitor->Enemy.n3.hp;
    cycleLifeMonitor.Enemy.n4.last_hp = _cycleLifeMonitor->Enemy.n4.hp;
    cycleLifeMonitor.Enemy.n7.last_hp = _cycleLifeMonitor->Enemy.n7.hp;
}

/**
 * @brief 循环生命监测 敌方买活监测
 * 
 */
static void CycleLifeMonitor_EnemyBuyLifeDetect()
{
    if(_cycleLifeMonitor->Enemy.n1.last_hp <= 0 && _cycleLifeMonitor->Enemy.n1.hp >= 200)
        cycleLifeMonitor.Enemy.n1.buyLife_Flag = 1;
    if(_cycleLifeMonitor->Enemy.n2.last_hp <= 0 && _cycleLifeMonitor->Enemy.n2.hp >= 200)
        cycleLifeMonitor.Enemy.n2.buyLife_Flag = 1;
    if(_cycleLifeMonitor->Enemy.n3.last_hp <= 0 && _cycleLifeMonitor->Enemy.n3.hp >= 200)
        cycleLifeMonitor.Enemy.n3.buyLife_Flag = 1;
    if(_cycleLifeMonitor->Enemy.n4.last_hp <= 0 && _cycleLifeMonitor->Enemy.n4.hp >= 200)
        cycleLifeMonitor.Enemy.n4.buyLife_Flag = 1;
    if(_cycleLifeMonitor->Enemy.n7.last_hp <= 0 && _cycleLifeMonitor->Enemy.n7.hp >= 200)
        cycleLifeMonitor.Enemy.n7.buyLife_Flag = 1;
}

/**
 * @brief 循环生命监测 己方死亡监测
 * 
 */
static void CycleLifeMonitor_SelfDeathDetect()
{
    if(_cycleLifeMonitor->Self.n1.hp == 0 && _cycleLifeMonitor->Self.n1.caiSend_Flag == 0)
        cycleLifeMonitor.Self.n1.caiSend_Flag = 1;
    if(_cycleLifeMonitor->Self.n2.hp == 0 && _cycleLifeMonitor->Self.n2.caiSend_Flag == 0)
        cycleLifeMonitor.Self.n2.caiSend_Flag = 1;
    if(_cycleLifeMonitor->Self.n3.hp == 0 && _cycleLifeMonitor->Self.n3.caiSend_Flag == 0)
        cycleLifeMonitor.Self.n3.caiSend_Flag = 1;
    if(_cycleLifeMonitor->Self.n4.hp == 0 && _cycleLifeMonitor->Self.n4.caiSend_Flag == 0)
        cycleLifeMonitor.Self.n4.caiSend_Flag = 1;

    if(_cycleLifeMonitor->Self.n1.hp > 0)
        cycleLifeMonitor.Self.n1.caiSend_Flag = 0;
    if(_cycleLifeMonitor->Self.n2.hp > 0)
        cycleLifeMonitor.Self.n2.caiSend_Flag = 0;
    if(_cycleLifeMonitor->Self.n3.hp > 0)
        cycleLifeMonitor.Self.n3.caiSend_Flag = 0;
    if(_cycleLifeMonitor->Self.n4.hp > 0)
        cycleLifeMonitor.Self.n4.caiSend_Flag = 0;
}


/* End of CycleLifeMonitor ====================================================================*/