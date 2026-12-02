/** Include Header Files **/
#include "judge_receive.h"
#include "string.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"
/*
quu..__
 $$$b  `---.__
	"$$b        `--.                          ___.---uuudP
	 `$$b           `.__.------.__     __.---'      $$$$"              .
		 "$b          -'            `-.-'            $$$"              .'|
			 ".                                       d$"             _.'  |
				 `.   /                              ..."             .'     |
					 `./                           ..::-'            _.'       |
						/                         .:::-'            .-'         .'
					 :                          ::''\          _.'            |
					.' .-.             .-.           `.      .'               |
					: /'$$|           .@"$\           `.   .'              _.-'
				 .'|$u$$|          |$$,$$|           |  <            _.-'
				 | `:$$:'          :$$$$$:           `.  `.       .-'
				 :                  `"--'             |    `-.     \
				:##.       ==             .###.       `.      `.    `\
				|##:                      :###:        |        >     >
				|#'     `..'`..'          `###'        x:      /     /
				 \                                   xXX|     /    ./
					\                                xXXX'|    /   ./
					/`-.                                  `.  /   /
				 :    `-  ...........,                   | /  .'
				 |         ``:::::::'       .            |<    `.
				 |             ```          |           x| \ `.:``.
				 |                         .'    /'   xXX|  `:`M`M':.
				 |    |                    ;    /:' xXXX'|  -'MMMMM:'
				 `.  .'                   :    /:'       |-'MMMM.-'
					|  |                   .'   /'        .'MMM.-'
					`'`'                   :  ,'          |MMM<
						|                     `'            |tbap\
						 \                                  :MM.-'
							\                 |              .''
							 \.               `.            /
								/     .:::::::.. :           /
							 |     .:::::::::::`.         /
							 |   .:::------------\       /
							/   .''               >::'  /
							`',:                 :    .'
																	 `:.:'怎么这么肥啊跟萝卜似的
 
*/
/** Variables Definition **/

ext_game_status_t                ext_game_status;            //0X0001
ext_game_result_t                ext_game_result;            //0X0002
ext_game_robot_HP_t              ext_game_robot_HP;          //0X0003
ext_event_data_t                 ext_event_data;             //0X0101
ext_referee_warning_t            ext_referee_warning;        //0X0104
ext_dart_info_t                  ext_dart_info;              //0X0105
ext_robot_status_t               ext_game_robot_status;      //0X0201
ext_power_heat_data_t            ext_power_heat_data;        //0X0202
ext_robot_pos_t                  ext_robot_pos;              //0X0203
ext_buff_t                       ext_buff;                   //0X0204
ext_hurt_data_t                  ext_hurt_data;              //0X0206
ext_shoot_data_t                 ext_shoot_data;             //0X0207
ext_projectile_allowance_t       ext_projectile_allowance;   //0X0208
ext_rfid_status_t                ext_rfid_status;            //0X0209
ext_dart_client_cmd_t            ext_dart_client_cmd;        //0X020A
ext_ground_robot_position_t      ext_ground_robot_pos;       //0X020B
ext_radar_mark_data_t            ext_radar_mark_data;        //0X020C
ext_sentry_info_t                ext_sentry_info;            //0X020D
ext_radar_info_t                 ext_radar_info;             //0X020E
ext_robot_interaction_data_t     ext_robot_interaction_data; //0X0301
ext_map_command_t                ext_map_command;            //0X0303
ext_map_robot_data_t             ext_map_robot_data;         //0X0305
ext_map_data_t                   ext_map_data;               //0X0307
ext_custom_info_t                ext_custom_info;            //0X0308
ext_custom_robot_data_t          ext_custom_robot_data;      //0X0302
ext_robot_custom_data_t          ext_robot_custom_data;      //0X0309
ext_robot_custom_client_data_t   ext_robot_custom_client_data; //0X0310
ext_client_custom_robot_data_t   ext_client_custom_robot_data; //0X0311
ext_custom_client_data_t         ext_custom_client_data;     //0X0306
RadarData_t                      radar_data;        /* 0x02B0 雷达机器人信息 0511新增/0518更新cmd_id */
EventInfoData_t                  event_info_data;   /* 0x02A0 雷达事件信息   0513新增/0518更新格式   */
uint8_t                          radar_outpost_alive = 0U; /* 0x02C0 前哨站存活 0518新增 */

extern RefereeData_t RefereeData;
extern uint8_t uart7RecBuffer[DISTANCE_DMA_SIZE];
volatile RefereeParseMonitor_t refereeParseMonitor = {0};

#define REFEREE_PARSE_BUFFER_SIZE (REFEREE_DMA_SIZE * 2U)
static uint8_t referee_parse_buffer[REFEREE_PARSE_BUFFER_SIZE];
static uint16_t referee_parse_size = 0U;
static uint16_t robot_interaction_user_data_size = 0U;

static uint16_t RefereeReadU16LE(const uint8_t *src)
{
    return (uint16_t)(src[0] | ((uint16_t)src[1] << 8));
}

static uint32_t RefereeReadU32LE(const uint8_t *src)
{
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8) |
           ((uint32_t)src[2] << 16) |
           ((uint32_t)src[3] << 24);
}

static uint64_t RefereeReadU64LE(const uint8_t *src)
{
    uint64_t value = 0U;
    uint8_t i;

    for (i = 0U; i < 8U; ++i) {
        value |= ((uint64_t)src[i] << ((uint64_t)i * 8ULL));
    }
    return value;
}

static float RefereeReadFloatLE(const uint8_t *src)
{
    uint32_t raw = RefereeReadU32LE(src);
    float value;

    memcpy(&value, &raw, sizeof(value));
    return value;
}

static uint16_t RefereeReadU16BE(const uint8_t *src)
{
    return (uint16_t)(((uint16_t)src[0] << 8) | src[1]);
}

void RefereeRec(void){
  HAL_UARTEx_ReceiveToIdle_DMA(&REFEREE_HUART, REFEREERecBuffer, REFEREE_DMA_SIZE);			
  CLEAR_BIT(((DMA_Stream_TypeDef   *)(REFEREE_HUART.hdmarx)->Instance)->CR, DMA_IT_HT);
}

static uint8_t RefereeLengthCanTruncate(uint16_t cmd_id, uint16_t dest_size, uint16_t data_length)
{
    switch (cmd_id) {
    case ROBOT_POS:
        return (uint8_t)((dest_size == ROBOT_POS_DATA_SIZE) && (data_length == 16U));

    case PROJECTILE_ALLOWANCE:
        return (uint8_t)((dest_size == PROJECTILE_ALLOWANCE_DATA_SIZE) && (data_length == 6U));

    case MAP_COMMAND:
        return (uint8_t)((dest_size == MAP_COMMAND_DATA_SIZE) && (data_length == 15U));

    case MAP_DATA:
        return (uint8_t)((dest_size == MAP_DATA_DATA_SIZE) && (data_length == 103U));

    default:
        return 0U;
    }
}

static uint8_t RefereePrepareFixedCopy(uint16_t cmd_id, uint16_t dest_size, uint16_t data_length)
{
    refereeParseMonitor.last_copy_cmd_id = cmd_id;
    refereeParseMonitor.last_copy_data_length = data_length;
    refereeParseMonitor.last_copy_dest_size = dest_size;

    if (data_length != dest_size) {
        if (RefereeLengthCanTruncate(cmd_id, dest_size, data_length) == 0U) {
            refereeParseMonitor.copy_mismatch_count++;
            return 0U;
        }
    }

    refereeParseMonitor.copy_ok_count++;
    return 1U;
}

static void RefereeCopyVariableData(void *dest, uint16_t dest_size, uint16_t data_length, const uint8_t *src)
{
    uint16_t copy_size = data_length;

    memset(dest, 0, dest_size);
    if (copy_size > dest_size) {
        copy_size = dest_size;
    }

    if (copy_size > 0U) {
        memcpy(dest, src, copy_size);
    }
    refereeParseMonitor.copy_ok_count++;
}

static uint8_t RefereeDecodeFixedData(uint16_t cmd_id, uint16_t data_length, const uint8_t *src)
{
    if (src == NULL) {
        return 0U;
    }

    switch (cmd_id) {
    case GAME_STATUS:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_game_status), data_length) == 0U) {
            return 0U;
        }
        ext_game_status.game_type = src[0] & 0x0FU;
        ext_game_status.game_progress = (src[0] >> 4) & 0x0FU;
        ext_game_status.stage_remain_time = RefereeReadU16LE(src + 1U);
        ext_game_status.SyncTimeStamp = RefereeReadU64LE(src + 3U);
        return 1U;

    case GAME_RESULT:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_game_result), data_length) == 0U) {
            return 0U;
        }
        ext_game_result.winner = src[0];
        return 1U;

    case ROBOT_HP:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_game_robot_HP), data_length) == 0U) {
            return 0U;
        }
        ext_game_robot_HP.ally_1_robot_HP = RefereeReadU16LE(src + 0U);
        ext_game_robot_HP.ally_2_robot_HP = RefereeReadU16LE(src + 2U);
        ext_game_robot_HP.ally_3_robot_HP = RefereeReadU16LE(src + 4U);
        ext_game_robot_HP.ally_4_robot_HP = RefereeReadU16LE(src + 6U);
        ext_game_robot_HP.reserved = RefereeReadU16LE(src + 8U);
        ext_game_robot_HP.ally_7_robot_HP = RefereeReadU16LE(src + 10U);
        ext_game_robot_HP.ally_outpost_HP = RefereeReadU16LE(src + 12U);
        ext_game_robot_HP.ally_base_HP = RefereeReadU16LE(src + 14U);
        return 1U;

    case EVENT_DATA:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_event_data), data_length) == 0U) {
            return 0U;
        }
        ext_event_data.event_data = RefereeReadU32LE(src);
        return 1U;

    case REFEREE_WARNING:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_referee_warning), data_length) == 0U) {
            return 0U;
        }
        ext_referee_warning.level = src[0];
        ext_referee_warning.offending_robot_id = src[1];
        ext_referee_warning.count = src[2];
        return 1U;

    case DART_INFO:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_dart_info), data_length) == 0U) {
            return 0U;
        }
        ext_dart_info.dart_remaining_time = src[0];
        ext_dart_info.dart_info = RefereeReadU16LE(src + 1U);
        return 1U;

    case ROBOT_STATUS:
    {
        uint8_t power_management;

        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_game_robot_status), data_length) == 0U) {
            return 0U;
        }
        ext_game_robot_status.robot_id = src[0];
        ext_game_robot_status.robot_level = src[1];
        ext_game_robot_status.current_HP = RefereeReadU16LE(src + 2U);
        ext_game_robot_status.maximum_HP = RefereeReadU16LE(src + 4U);
        ext_game_robot_status.shooter_barrel_cooling_value = RefereeReadU16LE(src + 6U);
        ext_game_robot_status.shooter_barrel_heat_limit = RefereeReadU16LE(src + 8U);
        ext_game_robot_status.chassis_power_limit = RefereeReadU16LE(src + 10U);
        power_management = src[12];
        ext_game_robot_status.power_management_gimbal_output = power_management & 0x01U;
        ext_game_robot_status.power_management_chassis_output = (power_management >> 1U) & 0x01U;
        ext_game_robot_status.power_management_shooter_output = (power_management >> 2U) & 0x01U;
        return 1U;
    }

    case POWER_HEAT_DATA:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_power_heat_data), data_length) == 0U) {
            return 0U;
        }
        ext_power_heat_data.reserved_1 = RefereeReadU16LE(src + 0U);
        ext_power_heat_data.reserved_2 = RefereeReadU16LE(src + 2U);
        ext_power_heat_data.reserved_3 = RefereeReadFloatLE(src + 4U);
        ext_power_heat_data.buffer_energy = RefereeReadU16LE(src + 8U);
        ext_power_heat_data.shooter_17mm_barrel_heat = RefereeReadU16LE(src + 10U);
        ext_power_heat_data.shooter_42mm_barrel_heat = RefereeReadU16LE(src + 12U);
        return 1U;

    case ROBOT_POS:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_robot_pos), data_length) == 0U) {
            return 0U;
        }
        ext_robot_pos.x = RefereeReadFloatLE(src + 0U);
        ext_robot_pos.y = RefereeReadFloatLE(src + 4U);
        ext_robot_pos.angle = RefereeReadFloatLE(src + 8U);
        return 1U;

    case BUFF:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_buff), data_length) == 0U) {
            return 0U;
        }
        ext_buff.recovery_buff = src[0];
        ext_buff.cooling_buff = RefereeReadU16LE(src + 1U);
        ext_buff.defence_buff = src[3];
        ext_buff.vulnerability_buff = src[4];
        ext_buff.attack_buff = RefereeReadU16LE(src + 5U);
        ext_buff.remaining_energy = src[7];
        return 1U;

    case HURT_DATA:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_hurt_data), data_length) == 0U) {
            return 0U;
        }
        ext_hurt_data.armor_id = src[0] & 0x0FU;
        ext_hurt_data.HP_deduction_reason = (src[0] >> 4U) & 0x0FU;
        return 1U;

    case SHOOT_DATA:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_shoot_data), data_length) == 0U) {
            return 0U;
        }
        ext_shoot_data.bullet_type = src[0];
        ext_shoot_data.shooter_number = src[1];
        ext_shoot_data.launching_frequency = src[2];
        ext_shoot_data.initial_speed = RefereeReadFloatLE(src + 3U);
        return 1U;

    case PROJECTILE_ALLOWANCE:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_projectile_allowance), data_length) == 0U) {
            return 0U;
        }
        ext_projectile_allowance.projectile_allowance_17mm = RefereeReadU16LE(src + 0U);
        ext_projectile_allowance.projectile_allowance_42mm = RefereeReadU16LE(src + 2U);
        ext_projectile_allowance.remaining_gold_coin = RefereeReadU16LE(src + 4U);
        ext_projectile_allowance.projectile_allowance_fortress =
            (data_length >= 8U) ? RefereeReadU16LE(src + 6U) : 0U;
        return 1U;

    case RFID_STATUS:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_rfid_status), data_length) == 0U) {
            return 0U;
        }
        ext_rfid_status.rfid_status = RefereeReadU32LE(src);
        ext_rfid_status.rfid_status_2 = src[4];
        return 1U;

    case DART_CLIENT_CMD:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_dart_client_cmd), data_length) == 0U) {
            return 0U;
        }
        ext_dart_client_cmd.dart_launch_opening_status = src[0];
        ext_dart_client_cmd.reserved = src[1];
        ext_dart_client_cmd.target_change_time = RefereeReadU16LE(src + 2U);
        ext_dart_client_cmd.latest_launch_cmd_time = RefereeReadU16LE(src + 4U);
        return 1U;

    case GROUND_ROBOT_POS:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_ground_robot_pos), data_length) == 0U) {
            return 0U;
        }
        ext_ground_robot_pos.hero_x = RefereeReadFloatLE(src + 0U);
        ext_ground_robot_pos.hero_y = RefereeReadFloatLE(src + 4U);
        ext_ground_robot_pos.engineer_x = RefereeReadFloatLE(src + 8U);
        ext_ground_robot_pos.engineer_y = RefereeReadFloatLE(src + 12U);
        ext_ground_robot_pos.standard_3_x = RefereeReadFloatLE(src + 16U);
        ext_ground_robot_pos.standard_3_y = RefereeReadFloatLE(src + 20U);
        ext_ground_robot_pos.standard_4_x = RefereeReadFloatLE(src + 24U);
        ext_ground_robot_pos.standard_4_y = RefereeReadFloatLE(src + 28U);
        ext_ground_robot_pos.reserved_1 = RefereeReadFloatLE(src + 32U);
        ext_ground_robot_pos.reserved_2 = RefereeReadFloatLE(src + 36U);
        return 1U;

    case RADAR_MARK_DATA:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_radar_mark_data), data_length) == 0U) {
            return 0U;
        }
        ext_radar_mark_data.mark_progress = RefereeReadU16LE(src);
        return 1U;

    case SENTRY_INFO:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_sentry_info), data_length) == 0U) {
            return 0U;
        }
        ext_sentry_info.sentry_info = RefereeReadU32LE(src);
        ext_sentry_info.sentry_info_2 = RefereeReadU16LE(src + 4U);
        return 1U;

    case RADAR_INFO:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_radar_info), data_length) == 0U) {
            return 0U;
        }
        ext_radar_info.radar_info = src[0];
        return 1U;

    case MAP_COMMAND:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_map_command), data_length) == 0U) {
            return 0U;
        }
        ext_map_command.target_position_x = RefereeReadFloatLE(src + 0U);
        ext_map_command.target_position_y = RefereeReadFloatLE(src + 4U);
        ext_map_command.cmd_keyboard = src[8];
        ext_map_command.target_robot_id = src[9];
        ext_map_command.cmd_source = RefereeReadU16LE(src + 10U);
        return 1U;

    case MAP_ROBOT_DATA:
    {
        uint16_t *position = &ext_map_robot_data.opponent_hero_position_x;
        uint8_t i;

        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_map_robot_data), data_length) == 0U) {
            return 0U;
        }
        for (i = 0U; i < 24U; ++i) {
            position[i] = RefereeReadU16LE(src + ((uint16_t)i * 2U));
        }
        return 1U;
    }

    case CUSTOM_CLIENT_DATA:
    {
        uint16_t x_mouse;
        uint16_t y_mouse;

        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_custom_client_data), data_length) == 0U) {
            return 0U;
        }
        ext_custom_client_data.key_value = RefereeReadU16LE(src + 0U);
        x_mouse = RefereeReadU16LE(src + 2U);
        y_mouse = RefereeReadU16LE(src + 4U);
        ext_custom_client_data.x_position = x_mouse & 0x0FFFU;
        ext_custom_client_data.mouse_left = (x_mouse >> 12U) & 0x0FU;
        ext_custom_client_data.y_position = y_mouse & 0x0FFFU;
        ext_custom_client_data.mouse_right = (y_mouse >> 12U) & 0x0FU;
        ext_custom_client_data.reserved = RefereeReadU16LE(src + 6U);
        return 1U;
    }

    case MAP_DATA:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_map_data), data_length) == 0U) {
            return 0U;
        }
        memset(&ext_map_data, 0, sizeof(ext_map_data));
        ext_map_data.intention = src[0];
        ext_map_data.start_position_x = RefereeReadU16LE(src + 1U);
        ext_map_data.start_position_y = RefereeReadU16LE(src + 3U);
        memcpy(ext_map_data.delta_x, src + 5U, sizeof(ext_map_data.delta_x));
        memcpy(ext_map_data.delta_y, src + 54U, sizeof(ext_map_data.delta_y));
        ext_map_data.sender_id = (data_length >= 105U) ? RefereeReadU16LE(src + 103U) : 0U;
        return 1U;

    case CUSTOM_INFO:
        if (RefereePrepareFixedCopy(cmd_id, sizeof(ext_custom_info), data_length) == 0U) {
            return 0U;
        }
        ext_custom_info.sender_id = RefereeReadU16LE(src + 0U);
        ext_custom_info.receiver_id = RefereeReadU16LE(src + 2U);
        memcpy(ext_custom_info.user_data, src + 4U, sizeof(ext_custom_info.user_data));
        return 1U;

    default:
        return 0U;
    }
}

/**
 * @brief  裁判系统接收数据函数
 * @note   
 * @param  judgereceive_counter: 当前接收数据长度
 * @retval None
 */
void RefereeReceive(uint16_t judge_receive_counter,uint8_t* judge_receive_buffer)
{
    uint16_t Judge_SOF = 0U;
    uint16_t unprocessed_length;

    if ((judge_receive_buffer == NULL) || (judge_receive_counter == 0U)) {
        return;
    }

    if ((uint32_t)referee_parse_size + judge_receive_counter > REFEREE_PARSE_BUFFER_SIZE) {
        referee_parse_size = 0U;
        refereeParseMonitor.parse_overflow_count++;
    }

    memcpy(referee_parse_buffer + referee_parse_size, judge_receive_buffer, judge_receive_counter);
    referee_parse_size = (uint16_t)(referee_parse_size + judge_receive_counter);

    while (Judge_SOF < referee_parse_size)
    {
        uint16_t DataLength;
        uint16_t Judge_CmdID;
        uint16_t remain_length;
        uint32_t frame_length;

        if (referee_parse_buffer[Judge_SOF] != 0xA5U)
        {
            Judge_SOF++;
            refereeParseMonitor.sof_skip_count++;
            continue;
        }

        remain_length = referee_parse_size - Judge_SOF;
        if (remain_length < JUDGE_DATA_LENGTH(0))
        {
            refereeParseMonitor.partial_frame_count++;
            break;
        }

        DataLength = referee_parse_buffer[JUDGE_DATALENGTH_OFFSET + Judge_SOF] |
                     (referee_parse_buffer[JUDGE_DATALENGTH_OFFSET + 1U + Judge_SOF] << 8);
        frame_length = (uint32_t)DataLength + JUDGE_DATA_LENGTH(0);
        if (frame_length > REFEREE_PARSE_BUFFER_SIZE)
        {
            Judge_SOF++;
            refereeParseMonitor.invalid_length_count++;
            continue;
        }

        if (frame_length > remain_length)
        {
            refereeParseMonitor.partial_frame_count++;
            break;
        }

        Judge_CmdID = referee_parse_buffer[JUDGE_CMDID_OFFSET + Judge_SOF] |
                      (referee_parse_buffer[JUDGE_CMDID_OFFSET + 1U + Judge_SOF] << 8);

        refereeParseMonitor.last_cmd_id = Judge_CmdID;
        refereeParseMonitor.last_data_length = DataLength;
        refereeParseMonitor.last_frame_length = (uint16_t)frame_length;
        refereeParseMonitor.last_seq = referee_parse_buffer[JUDGE_SEQ_OFFSET + Judge_SOF];

        if (!Verify_CRC_Check_Sum(referee_parse_buffer + Judge_SOF, DataLength))
        {
            Judge_SOF++;
            refereeParseMonitor.crc_fail_count++;
            continue;
        }

        refereeParseMonitor.frame_ok_count++;
        refereeParseMonitor.last_payload_head_size =
            (DataLength < sizeof(refereeParseMonitor.last_payload_head)) ?
            (uint8_t)DataLength :
            (uint8_t)sizeof(refereeParseMonitor.last_payload_head);
        memset((void *)refereeParseMonitor.last_payload_head, 0, sizeof(refereeParseMonitor.last_payload_head));
        memcpy((void *)refereeParseMonitor.last_payload_head,
               referee_parse_buffer + JUDGE_DATA_OFFSET + Judge_SOF,
               refereeParseMonitor.last_payload_head_size);
        Referee_Receive_Data_Processing(Judge_SOF, Judge_CmdID, referee_parse_buffer);
        Judge_SOF += (uint16_t)frame_length;
    }

    unprocessed_length = referee_parse_size - Judge_SOF;
    if ((unprocessed_length > 0U) && (Judge_SOF > 0U)) {
        memmove(referee_parse_buffer, referee_parse_buffer + Judge_SOF, unprocessed_length);
    }
    referee_parse_size = unprocessed_length;
}
/**
  * @brief  裁判系统数据处理
  * @param  SOF：   头帧偏移量
  * @param  CmdID： 数据帧的ID
  * @retval None
  * @note	  None
  */
extern int16_t send_speed;
uint32_t speed_timestamp = 0;
uint8_t send_permitt;
void Referee_Receive_Data_Processing(uint16_t SOF, uint16_t CmdID, uint8_t* judge_receive_buffer)
{
    uint16_t data_length = judge_receive_buffer[JUDGE_DATALENGTH_OFFSET + SOF] |
                           (judge_receive_buffer[JUDGE_DATALENGTH_OFFSET + 1U + SOF] << 8);
    const uint8_t *payload = judge_receive_buffer + JUDGE_DATA_OFFSET + SOF;

    RefereeData.TimeStamp = xTaskGetTickCount();
    switch (CmdID)
    {
    case GAME_STATUS:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break; 

    case GAME_RESULT:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case ROBOT_HP:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case EVENT_DATA:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case REFEREE_WARNING:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case DART_INFO:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case ROBOT_STATUS:
        if (data_length >= ROBOT_STATUS_DATA_SIZE) {
            refereeParseMonitor.last_robot_status_chassis_power_limit_le = RefereeReadU16LE(payload + 10U);
            refereeParseMonitor.last_robot_status_chassis_power_limit_be = RefereeReadU16BE(payload + 10U);
        }
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case POWER_HEAT_DATA:
        if (data_length >= POWER_HEAT_DATA_SIZE) {
            refereeParseMonitor.last_power_heat_buffer_energy_le = RefereeReadU16LE(payload + 8U);
            refereeParseMonitor.last_power_heat_buffer_energy_be = RefereeReadU16BE(payload + 8U);
            refereeParseMonitor.last_power_heat_shooter_17mm_le = RefereeReadU16LE(payload + 10U);
            refereeParseMonitor.last_power_heat_shooter_17mm_be = RefereeReadU16BE(payload + 10U);
        }
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case ROBOT_POS:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case BUFF:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case HURT_DATA:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case SHOOT_DATA:
        if (RefereeDecodeFixedData(CmdID, data_length, payload)) {
            speed_timestamp = xTaskGetTickCount();
            send_speed = ext_shoot_data.initial_speed * 10;
            send_permitt = 1;
        }
        break;

    case PROJECTILE_ALLOWANCE:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case RFID_STATUS:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case DART_CLIENT_CMD:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case GROUND_ROBOT_POS:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case RADAR_MARK_DATA:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case SENTRY_INFO:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case RADAR_INFO:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case ROBOT_INTERACTION_DATA:
        memset(&ext_robot_interaction_data, 0, sizeof(ext_robot_interaction_data));
        robot_interaction_user_data_size = 0U;
        if (data_length >= 6U) {
            uint16_t copy_size = data_length - 6U;

            ext_robot_interaction_data.data_cmd_id = RefereeReadU16LE(payload + 0U);
            ext_robot_interaction_data.sender_id = RefereeReadU16LE(payload + 2U);
            ext_robot_interaction_data.receiver_id = RefereeReadU16LE(payload + 4U);
            if (copy_size > sizeof(ext_robot_interaction_data.user_data)) {
                copy_size = sizeof(ext_robot_interaction_data.user_data);
            }
            if (copy_size > 0U) {
                memcpy(ext_robot_interaction_data.user_data, payload + 6U, copy_size);
            }
            robot_interaction_user_data_size = copy_size;
            refereeParseMonitor.copy_ok_count++;
            ParseRadarData();
            ParseEventInfoData();
            ParseOutpostAliveData();
        } else {
            refereeParseMonitor.copy_mismatch_count++;
        }
        break;

    case CUSTOM_ROBOT_DATA:
        RefereeCopyVariableData(&ext_custom_robot_data, sizeof(ext_custom_robot_data), data_length, payload);
        break;

    case MAP_COMMAND:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case MAP_ROBOT_DATA:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case CUSTOM_CLIENT_DATA:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case MAP_DATA:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case CUSTOM_INFO:
        RefereeDecodeFixedData(CmdID, data_length, payload);
        break;

    case ROBOT_CUSTOM_DATA:
        RefereeCopyVariableData(&ext_robot_custom_data, sizeof(ext_robot_custom_data), data_length, payload);
        break;

    case ROBOT_CUSTOM_CLIENT_DATA:
        RefereeCopyVariableData(&ext_robot_custom_client_data, sizeof(ext_robot_custom_client_data), data_length, payload);
        break;

    case CLIENT_CUSTOM_ROBOT_DATA:
        RefereeCopyVariableData(&ext_client_custom_robot_data, sizeof(ext_client_custom_robot_data), data_length, payload);
        break;

    default:
        break;
    }
}

void ParseRadarData(void)
{
    if (ext_robot_interaction_data.data_cmd_id == RADAR_CUSTOM_CMD_ID)
    {
        uint8_t i;
        const uint8_t *payload = ext_robot_interaction_data.user_data;

        if (robot_interaction_user_data_size < sizeof(radar_data)) {
            return;
        }

        for (i = 0U; i < 5U; ++i) {
            radar_data.robot[i].position_x = RefereeReadU16LE(payload + 0U);
            radar_data.robot[i].position_y = RefereeReadU16LE(payload + 2U);
            radar_data.robot[i].hp = RefereeReadU16LE(payload + 4U);
            radar_data.robot[i].remaining_bullets = RefereeReadU16LE(payload + 6U);
            payload += sizeof(RadarRobotInfo_t);
        }
    }
}

/* 0513新增/0518更新：payload 新格式 = event(4B LE, bytes 0-3) + remaining_gold(2B LE, bytes 4-5) */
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

/* 0518新增：雷达 0x02C0 前哨站存活状态 */
void ParseOutpostAliveData(void)
{
    if (ext_robot_interaction_data.data_cmd_id == OUTPOST_ALIVE_CUSTOM_CMD_ID)
    {
        if (robot_interaction_user_data_size >= 1U) {
            radar_outpost_alive = ext_robot_interaction_data.user_data[0] ? 1U : 0U;
        }
    }
}
/*------------------------------------------------------DJI校验程序--------------------------------------------------------------*/
//crc8 generator polynomial:G(x)=x8+x5+x4+1
const unsigned char CRC8_INIT = 0xff;
const unsigned char CRC8_TAB[256] =  
{  
    0x00, 0x5e, 0xbc, 0xe2, 0x61, 0x3f, 0xdd, 0x83, 0xc2, 0x9c, 0x7e, 0x20, 0xa3, 0xfd, 0x1f, 0x41,  
    0x9d, 0xc3, 0x21, 0x7f, 0xfc, 0xa2, 0x40, 0x1e, 0x5f, 0x01, 0xe3, 0xbd, 0x3e, 0x60, 0x82, 0xdc, 
    0x23, 0x7d, 0x9f, 0xc1, 0x42, 0x1c, 0xfe, 0xa0, 0xe1, 0xbf, 0x5d, 0x03, 0x80, 0xde, 0x3c, 0x62, 
    0xbe, 0xe0, 0x02, 0x5c, 0xdf, 0x81, 0x63, 0x3d, 0x7c, 0x22, 0xc0, 0x9e, 0x1d, 0x43, 0xa1, 0xff, 
    0x46, 0x18, 0xfa, 0xa4, 0x27, 0x79, 0x9b, 0xc5, 0x84, 0xda, 0x38, 0x66, 0xe5, 0xbb, 0x59, 0x07, 
    0xdb, 0x85, 0x67, 0x39, 0xba, 0xe4, 0x06, 0x58, 0x19, 0x47, 0xa5, 0xfb, 0x78, 0x26, 0xc4, 0x9a, 
    0x65, 0x3b, 0xd9, 0x87, 0x04, 0x5a, 0xb8, 0xe6, 0xa7, 0xf9, 0x1b, 0x45, 0xc6, 0x98, 0x7a, 0x24, 
    0xf8, 0xa6, 0x44, 0x1a, 0x99, 0xc7, 0x25, 0x7b, 0x3a, 0x64, 0x86, 0xd8, 0x5b, 0x05, 0xe7, 0xb9,  
    0x8c, 0xd2, 0x30, 0x6e, 0xed, 0xb3, 0x51, 0x0f, 0x4e, 0x10, 0xf2, 0xac, 0x2f, 0x71, 0x93, 0xcd, 
    0x11, 0x4f, 0xad, 0xf3, 0x70, 0x2e, 0xcc, 0x92, 0xd3, 0x8d, 0x6f, 0x31, 0xb2, 0xec, 0x0e, 0x50, 
    0xaf, 0xf1, 0x13, 0x4d, 0xce, 0x90, 0x72, 0x2c, 0x6d, 0x33, 0xd1, 0x8f, 0x0c, 0x52, 0xb0, 0xee, 
    0x32, 0x6c, 0x8e, 0xd0, 0x53, 0x0d, 0xef, 0xb1, 0xf0, 0xae, 0x4c, 0x12, 0x91, 0xcf, 0x2d, 0x73, 
    0xca, 0x94, 0x76, 0x28, 0xab, 0xf5, 0x17, 0x49, 0x08, 0x56, 0xb4, 0xea, 0x69, 0x37, 0xd5, 0x8b, 
    0x57, 0x09, 0xeb, 0xb5, 0x36, 0x68, 0x8a, 0xd4, 0x95, 0xcb, 0x29, 0x77, 0xf4, 0xaa, 0x48, 0x16, 
    0xe9, 0xb7, 0x55, 0x0b, 0x88, 0xd6, 0x34, 0x6a, 0x2b, 0x75, 0x97, 0xc9, 0x4a, 0x14, 0xf6, 0xa8,  
    0x74, 0x2a, 0xc8, 0x96, 0x15, 0x4b, 0xa9, 0xf7, 0xb6, 0xe8, 0x0a, 0x54, 0xd7, 0x89, 0x6b, 0x35,  
};
unsigned char Get_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength, unsigned char ucCRC8)
{
  unsigned char ucIndex;
  while (dwLength--)
  {
    ucIndex = ucCRC8 ^ (*pchMessage++);
    ucCRC8 = CRC8_TAB[ucIndex];
  }
  return (ucCRC8);
}
/* 
** Descriptions: CRC8 Verify function 
** Input: Data to Verify,Stream length = Data + checksum 
** Output: True or False (CRC Verify Result) 
*/
unsigned int Verify_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength)
{
  unsigned char ucExpected = 0;
  if ((pchMessage == 0) || (dwLength <= 2))
    return 0;
  ucExpected = Get_CRC8_Check_Sum(pchMessage, dwLength - 1, CRC8_INIT);
  return (ucExpected == pchMessage[dwLength - 1]);
}
/* 
** Descriptions: append CRC8 to the end of data 
** Input: Data to CRC and append,Stream length = Data + checksum 
** Output: True or False (CRC Verify Result) 
*/
void Append_CRC8_Check_Sum(unsigned char *pchMessage, unsigned int dwLength)
{
  unsigned char ucCRC = 0;
  if ((pchMessage == 0) || (dwLength <= 2))
    return;
  ucCRC = Get_CRC8_Check_Sum((unsigned char *)pchMessage, dwLength - 1, CRC8_INIT);
  pchMessage[dwLength - 1] = ucCRC;
}
uint16_t CRC_INIT = 0xffff;
const uint16_t wCRC_Table[256] =
    {
        0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf,
        0x8c48, 0x9dc1, 0xaf5a, 0xbed3, 0xca6c, 0xdbe5, 0xe97e, 0xf8f7,
        0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
        0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876,
        0x2102, 0x308b, 0x0210, 0x1399, 0x6726, 0x76af, 0x4434, 0x55bd,
        0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
        0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c,
        0xbdcb, 0xac42, 0x9ed9, 0x8f50, 0xfbef, 0xea66, 0xd8fd, 0xc974,
        0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
        0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3,
        0x5285, 0x430c, 0x7197, 0x601e, 0x14a1, 0x0528, 0x37b3, 0x263a,
        0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
        0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9,
        0xef4e, 0xfec7, 0xcc5c, 0xddd5, 0xa96a, 0xb8e3, 0x8a78, 0x9bf1,
        0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
        0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70,
        0x8408, 0x9581, 0xa71a, 0xb693, 0xc22c, 0xd3a5, 0xe13e, 0xf0b7,
        0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
        0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036,
        0x18c1, 0x0948, 0x3bd3, 0x2a5a, 0x5ee5, 0x4f6c, 0x7df7, 0x6c7e,
        0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
        0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd,
        0xb58b, 0xa402, 0x9699, 0x8710, 0xf3af, 0xe226, 0xd0bd, 0xc134,
        0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
        0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3,
        0x4a44, 0x5bcd, 0x6956, 0x78df, 0x0c60, 0x1de9, 0x2f72, 0x3efb,
        0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
        0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a,
        0xe70e, 0xf687, 0xc41c, 0xd595, 0xa12a, 0xb0a3, 0x8238, 0x93b1,
        0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
        0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330,
        0x7bc7, 0x6a4e, 0x58d5, 0x495c, 0x3de3, 0x2c6a, 0x1ef1, 0x0f78};
/* 
** Descriptions: CRC16 checksum function 
** Input: Data to check,Stream length, initialized checksum 
** Output: CRC checksum 
*/
uint16_t Get_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength, uint16_t wCRC)
{
  uint8_t chData;
  if (pchMessage == NULL)
  {
    return 0xFFFF;
  }
  while (dwLength--)
  {
    chData = *pchMessage++;
    (wCRC) = ((uint16_t)(wCRC) >> 8) ^ wCRC_Table[((uint16_t)(wCRC) ^ (uint16_t)(chData)) & 0x00ff];
  }
  return wCRC;
}
/* 
** Descriptions: CRC16 Verify function 
** Input: Data to Verify,Stream length = Data + checksum 
** Output: True or False (CRC Verify Result) 
*/
uint32_t Verify_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength)
{
  uint16_t wExpected = 0;
  if ((pchMessage == NULL) || (dwLength <= 2))
  {
    return 0;
  }
  wExpected = Get_CRC16_Check_Sum(pchMessage, dwLength - 2, CRC_INIT);
  return ((wExpected & 0xff) == pchMessage[dwLength - 2] && ((wExpected >> 8) & 0xff) ==
                                                                pchMessage[dwLength - 1]);
}
/* 
** Descriptions: append CRC16 to the end of data 
** Input: Data to CRC and append,Stream length = Data + checksum 
** Output: True or False (CRC Verify Result) 
*/
void Append_CRC16_Check_Sum(uint8_t *pchMessage, uint32_t dwLength)
{
  uint16_t wCRC = 0;
  if ((pchMessage == NULL) || (dwLength <= 2))
  {
    return;
  }
  wCRC = Get_CRC16_Check_Sum((uint8_t *)pchMessage, dwLength - 2, CRC_INIT);
  pchMessage[dwLength - 2] = (uint8_t)(wCRC & 0x00ff);
  pchMessage[dwLength - 1] = (uint8_t)((wCRC >> 8) & 0x00ff);
}
/*------------------------------------------------------DJI校验程序--------------------------------------------------------------*/
