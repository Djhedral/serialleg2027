#include "can_driver.h"
#include "def_motor.h"
#include "cmsis_os.h"
#include "data_process.h"
#include "Safe.h"
#include "bsp_buzzer.h"
#include <string.h>
#define TORQUE2CURRENT(x) (x / 0.3f / 20.f * 16384 * M3508REDUCTION / BRANDMAOREDUCTION)
#define GIMBAL_POSE_TIMEOUT_TICKS pdMS_TO_TICKS(1000U)
#define AUTOAIM_TARGET_TIMEOUT_TICKS pdMS_TO_TICKS(100U)
#define SUPERCAP_STATE_CAN_ID 0x211U
#define SUPERCAP_DBG_POWER_CAN_ID 0x212U
#define SUPERCAP_DBG_CURRENT_LOOP_CAN_ID 0x213U
#define SUPERCAP_DBG_LEGACY_LOOP_CAN_ID 0x214U
#define SUPERCAP_FRAME_LEN 8U
#define SUPERCAP_DBG_POWER_VALID_MASK 0x01U
#define SUPERCAP_DBG_CURRENT_VALID_MASK 0x02U
#define SUPERCAP_DBG_LOOP_VALID_MASK 0x04U
extern SuperCapacity superCapacity;
extern RM3508_Type WheelMotor[2];
extern ChassisPose chassisPose;
typedef struct{
    float params[4];
    float sample[4];
    float Torque[2][4];
    float calculate_power;
    float total_output;
    float power_limit_scale;
    uint8_t superCapacity_charge_State;
    float permitted_power;
    float max_compensate_power;
}power_modle_t;
void power_cal_update(power_modle_t* power_modle);
void params_update(power_modle_t* power_modle,float actual_power);
extern power_modle_t power_modle;
static uint8_t gimbal_pc_mode = GIMBAL_PC_MODE_2;
static AutoAimTargetInfo autoAimTargetInfo = {0};
static GimbalPoseInfo gimbalPoseInfo = {0};

static uint32_t FdcanDataLengthToBytes(uint32_t data_length);

static uint16_t CanReadU16Le(const uint8_t *data)
{
	return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static int8_t CanReadI8(uint8_t data)
{
	return (int8_t)data;
}

static int16_t AutoAimTargetReadI16Le(const uint8_t *data)
{
	return (int16_t)CanReadU16Le(data);
}

static uint8_t CanRxHeaderHasPayload(const FDCAN_RxHeaderTypeDef *rx_header, uint32_t required_bytes)
{
	return (rx_header->IdType == FDCAN_STANDARD_ID) &&
		(rx_header->RxFrameType == FDCAN_DATA_FRAME) &&
		(FdcanDataLengthToBytes(rx_header->DataLength) >= required_bytes);
}

static void SuperCapacityUpdateState(const uint8_t data[SUPERCAP_FRAME_LEN], uint32_t now_tick)
{
	superCapacity.frame_counter++;
	superCapacity.cap_volt = (float)CanReadU16Le(&data[0]) / 100.0f;
	superCapacity.power_limit = (float)CanReadU16Le(&data[2]);
	superCapacity.real_power = (float)AutoAimTargetReadI16Le(&data[4]);
	superCapacity.input_total_power = (float)CanReadU16Le(&data[6]);
	superCapacity.debug_out_power = superCapacity.real_power;
	superCapacity.debug_cap_volt = superCapacity.cap_volt;
	superCapacity.timestamp = now_tick;
}

static void SuperCapacityUpdateDebugPower(const uint8_t data[SUPERCAP_FRAME_LEN], uint32_t now_tick)
{
	uint8_t status = data[0];

	superCapacity.debug_status = status;
	superCapacity.debug_loop_mode = status & 0x03U;
	superCapacity.debug_low_side_enabled = (uint8_t)((status & 0x04U) != 0U);
	superCapacity.debug_hard_power_loss_latch = (uint8_t)((status & 0x08U) != 0U);
	superCapacity.debug_allow_discharge = (uint8_t)((status & 0x10U) != 0U);
	superCapacity.debug_tx_fifo_free = data[1];
	superCapacity.debug_target_cap_power = (float)AutoAimTargetReadI16Le(&data[2]);
	superCapacity.debug_cap_power = (float)AutoAimTargetReadI16Le(&data[4]);
	superCapacity.debug_in_power = (float)AutoAimTargetReadI16Le(&data[6]);
	superCapacity.debug_power_frame_counter++;
	superCapacity.debug_power_timestamp = now_tick;
	superCapacity.debug_timestamp = now_tick;
	superCapacity.debug_last_id = SUPERCAP_DBG_POWER_CAN_ID;
	superCapacity.debug_valid_mask |= SUPERCAP_DBG_POWER_VALID_MASK;
}

static void SuperCapacityUpdateDebugCurrentLoop(const uint8_t data[SUPERCAP_FRAME_LEN], uint32_t now_tick)
{
	superCapacity.debug_charge_current = (float)CanReadI8(data[0]) / 2.0f;
	superCapacity.debug_smoothed_charge_current = (float)CanReadI8(data[1]) / 2.0f;
	superCapacity.debug_cap_current = (float)CanReadI8(data[2]) / 2.0f;
	superCapacity.debug_ratio = (float)data[3] / 255.0f;
	superCapacity.debug_cloop = (float)AutoAimTargetReadI16Le(&data[4]) / 1000.0f;
	superCapacity.debug_vloop = (float)AutoAimTargetReadI16Le(&data[6]) / 1000.0f;
	superCapacity.debug_current_frame_counter++;
	superCapacity.debug_current_timestamp = now_tick;
	superCapacity.debug_loop_frame_counter++;
	superCapacity.debug_loop_timestamp = now_tick;
	superCapacity.debug_timestamp = now_tick;
	superCapacity.debug_last_id = SUPERCAP_DBG_CURRENT_LOOP_CAN_ID;
	superCapacity.debug_valid_mask |=
		(SUPERCAP_DBG_CURRENT_VALID_MASK | SUPERCAP_DBG_LOOP_VALID_MASK);
}

static void SuperCapacityUpdateDebugLoop(const uint8_t data[SUPERCAP_FRAME_LEN], uint32_t now_tick)
{
	uint8_t status = data[6];

	superCapacity.debug_cloop = (float)AutoAimTargetReadI16Le(&data[0]) / 1000.0f;
	superCapacity.debug_vloop = (float)AutoAimTargetReadI16Le(&data[2]) / 1000.0f;
	superCapacity.debug_cap_volt = (float)CanReadU16Le(&data[4]) / 100.0f;
	superCapacity.debug_status = status;
	superCapacity.debug_loop_mode = status & 0x03U;
	superCapacity.debug_low_side_enabled = (uint8_t)((status & 0x04U) != 0U);
	superCapacity.debug_hard_power_loss_latch = (uint8_t)((status & 0x08U) != 0U);
	superCapacity.debug_allow_discharge = (uint8_t)((status & 0x10U) != 0U);
	superCapacity.debug_tx_fifo_free = data[7];
	superCapacity.debug_loop_frame_counter++;
	superCapacity.debug_loop_timestamp = now_tick;
	superCapacity.debug_timestamp = now_tick;
	superCapacity.debug_last_id = SUPERCAP_DBG_LEGACY_LOOP_CAN_ID;
	superCapacity.debug_valid_mask |= SUPERCAP_DBG_LOOP_VALID_MASK;
}

static uint32_t FdcanDataLengthToBytes(uint32_t data_length)
{
	uint32_t dlc = data_length;

	if(dlc > FDCAN_DLC_BYTES_64)
	{
		dlc = (data_length >> 16) & 0xFU;
	}

	switch(dlc)
	{
	case FDCAN_DLC_BYTES_0:
	case FDCAN_DLC_BYTES_1:
	case FDCAN_DLC_BYTES_2:
	case FDCAN_DLC_BYTES_3:
	case FDCAN_DLC_BYTES_4:
	case FDCAN_DLC_BYTES_5:
	case FDCAN_DLC_BYTES_6:
	case FDCAN_DLC_BYTES_7:
	case FDCAN_DLC_BYTES_8:
		return dlc;
	case FDCAN_DLC_BYTES_12:
		return 12U;
	case FDCAN_DLC_BYTES_16:
		return 16U;
	case FDCAN_DLC_BYTES_20:
		return 20U;
	case FDCAN_DLC_BYTES_24:
		return 24U;
	case FDCAN_DLC_BYTES_32:
		return 32U;
	case FDCAN_DLC_BYTES_48:
		return 48U;
	case FDCAN_DLC_BYTES_64:
		return 64U;
	default:
		return 0U;
	}
}

static void AutoAimTargetInfoUpdateFromFrame(const uint8_t data[8], uint32_t dlc_bytes)
{
	uint8_t unlit_outpost_candidate;
	uint8_t enemy_id;
	int16_t enemy_x_cm;
	int16_t enemy_y_cm;

	if(dlc_bytes != BOARD_AUTOAIM_TARGET_FRAME_LEN
		|| data[0] != BOARD_AUTOAIM_TARGET_SOF
		|| data[7] != BOARD_AUTOAIM_TARGET_EOF)
	{
		return;
	}

	unlit_outpost_candidate = (data[1] == 1U) ? 1U : 0U;
	enemy_id = data[2];
	enemy_x_cm = AutoAimTargetReadI16Le(&data[3]);
	enemy_y_cm = AutoAimTargetReadI16Le(&data[5]);

	if(enemy_id == 0U)
	{
		unlit_outpost_candidate = 0U;
		enemy_x_cm = 0;
		enemy_y_cm = 0;
	}

	autoAimTargetInfo.frame_counter++;
	autoAimTargetInfo.timestamp = xTaskGetTickCountFromISR();
	autoAimTargetInfo.valid = 1U;
	autoAimTargetInfo.unlit_outpost_candidate = unlit_outpost_candidate;
	autoAimTargetInfo.enemy_id = enemy_id;
	autoAimTargetInfo.enemy_x = (float)enemy_x_cm / 100.0f;
	autoAimTargetInfo.enemy_y = (float)enemy_y_cm / 100.0f;
	memcpy(autoAimTargetInfo.raw, data, BOARD_AUTOAIM_TARGET_FRAME_LEN);
}

uint8_t AutoAimTargetInfo_GetSnapshot(AutoAimTargetInfo *snapshot, uint32_t now_tick)
{
	if(snapshot == NULL)
	{
		return 0U;
	}

	taskENTER_CRITICAL();
	*snapshot = autoAimTargetInfo;
	taskEXIT_CRITICAL();

	if(snapshot->valid == 0U
		|| snapshot->timestamp == 0U
		|| (uint32_t)(now_tick - snapshot->timestamp) > AUTOAIM_TARGET_TIMEOUT_TICKS)
	{
		snapshot->valid = 0U;
		snapshot->unlit_outpost_candidate = 0U;
		snapshot->enemy_id = 0U;
		snapshot->enemy_x = 0.0f;
		snapshot->enemy_y = 0.0f;
		return 0U;
	}

	return 1U;
}

static HAL_StatusTypeDef SendGimbalCtrlCmd(const uint8_t adata[8], uint8_t marker)
{
	FDCAN_TxHeaderTypeDef TxHeader = {0};
	HAL_StatusTypeDef status;

	TxHeader.Identifier = Rst_ID;
	TxHeader.IdType = FDCAN_STANDARD_ID;
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;
	TxHeader.DataLength = FDCAN_DLC_BYTES_8;
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
	TxHeader.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
	TxHeader.MessageMarker = marker;

	status = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader, (uint8_t *)adata);
	can_runtime_monitor_note_tx_result(&hfdcan3, status == HAL_OK ? 1U : 0U);
	return status;
}
// if can bus is too busy to send frame,  hcan->ErrorCode |= HAL_CAN_ERROR_PARAM will be performed , pay attention 
/**
 * \brief CAN邮箱发送
 * \param[in] hcan CAN总线控制句柄
 * \param[in] std_id 目标节点标识符 
 * \param[in] aData 数据缓冲数组
 */ 
void M3508_CMD(float Output1_f, float Output2_f, uint16_t powerlimit, uint16_t Output4){
	int16_t Output1 = Limiter(TORQUE2CURRENT(Output1_f), 16380);
	int16_t Output2 = Limiter(TORQUE2CURRENT(Output2_f), 16380);
	int16_t Output3 = powerlimit;
	uint8_t adata[8] = {0};
	adata[0] = (uint8_t)(Output1 >> 8);		
	adata[1] = (uint8_t)Output1;
	adata[2] = (uint8_t)(Output2 >> 8);
	adata[3] = (uint8_t)Output2;
	adata[4] = (uint8_t)(Output3 >> 8);
	adata[5] = (uint8_t)Output3;
	adata[6] = (uint8_t)(Output4 >> 8);
	adata[7] = (uint8_t)Output4;
	fdcanx_send_data(&hfdcan2, 0x200, adata, 8);
	//can_transmit(&hcan2, 0x200, adata);
}
void CAN_Send(int16_t Output1, int16_t Output2, int16_t Output3, int16_t Output4)
{
	uint8_t adata[8] = {0};
	adata[0] = (uint8_t)(Output1 >> 8);		
	adata[1] = (uint8_t)Output1;
	adata[2] = (uint8_t)(Output2 >> 8);
	adata[3] = (uint8_t)Output2;
	adata[4] = (uint8_t)(Output3 >> 8);
	adata[5] = (uint8_t)Output3;
	adata[6] = (uint8_t)(Output4 >> 8);
	adata[7] = (uint8_t)Output4;
	
	fdcanx_send_data(&hfdcan2, 0x200, adata, 8);
}

uint8_t ChassisPose_IsGimbalOnline(void)
{
	TickType_t now = xTaskGetTickCount();

	return (chassisPose.is_valid != 0U) &&
		((now - chassisPose.timestamp) <= GIMBAL_POSE_TIMEOUT_TICKS);
}

uint8_t GimbalPoseInfo_GetSnapshot(GimbalPoseInfo *snapshot, uint32_t now_tick)
{
	if(snapshot == NULL)
	{
		return 0U;
	}

	taskENTER_CRITICAL();
	*snapshot = gimbalPoseInfo;
	taskEXIT_CRITICAL();

	if(snapshot->valid == 0U
		|| snapshot->timestamp == 0U
		|| (uint32_t)(now_tick - snapshot->timestamp) > GIMBAL_POSE_TIMEOUT_TICKS)
	{
		snapshot->valid = 0U;
		snapshot->pitch = 0.0f;
		snapshot->roll = 0.0f;
		snapshot->yaw = 0.0f;
		return 0U;
	}

	return 1U;
}

void ToggleGimbalPcMode(){
	uint8_t mode_cmd[8] = {
		GIMBAL_MODE_TOGGLE_CMD_0,
		GIMBAL_MODE_TOGGLE_CMD_1,
		GIMBAL_MODE_TOGGLE_CMD_1,
		GIMBAL_MODE_TOGGLE_CMD_0,
		0, 0, 0, 0
	};

	if (SendGimbalCtrlCmd(mode_cmd, 0x00) == HAL_OK) {
		gimbal_pc_mode = (gimbal_pc_mode == GIMBAL_PC_MODE_1) ? GIMBAL_PC_MODE_2 : GIMBAL_PC_MODE_1;
		Buzzer(gimbal_pc_mode == GIMBAL_PC_MODE_1 ? Off : TakeOff, 0);
	}
	return;
	uint8_t adata[8] = {0};	
	for (int i = 0; i < 8; i++) {
		adata[i] = i;
	}
	//adata[7] =0;
	FDCAN_TxHeaderTypeDef TxHeader;
	TxHeader.Identifier = Rst_ID;
	TxHeader.IdType = FDCAN_STANDARD_ID;																// 标准ID 
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;														// 数据帧 
	TxHeader.DataLength = FDCAN_DLC_BYTES_8;																		// 发送数据长度 
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// 设置错误状态指示 								
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;															// 不开启可变波特率 
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// 普通CAN格式 
	TxHeader.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;										// 用于发送事件FIFO控制
	TxHeader.MessageMarker = 0x11; 			// 用于复制到TX EVENT FIFO的消息Maker来识别消息状态，范围0到0xFF                
	
 	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader, adata);
}
void RstGimbal(){
	uint8_t reset_cmd[8] = {0};
	for (int i = 0; i < 8; i++) {
		reset_cmd[i] = i;
	}
	if (SendGimbalCtrlCmd(reset_cmd, 0x11) == HAL_OK) {
		gimbal_pc_mode = GIMBAL_PC_MODE_2;
	}
}
void RstGimbal_V(){
	uint8_t reset_cmd[8] = {0};
	for (int i = 0; i < 8; i++) {
		reset_cmd[i] = i;
	}
	if (SendGimbalCtrlCmd(reset_cmd, 0x00) == HAL_OK) {
		gimbal_pc_mode = GIMBAL_PC_MODE_2;
	}
	return;
		uint8_t adata[8] = {0};	
	for (int i = 0; i < 8; i++) {
		adata[i] = i;
	}
	//adata[7] =0;
	FDCAN_TxHeaderTypeDef TxHeader;
	TxHeader.Identifier = Rst_ID;
	TxHeader.IdType = FDCAN_STANDARD_ID;																// 标准ID 
	TxHeader.TxFrameType = FDCAN_DATA_FRAME;														// 数据帧 
	TxHeader.DataLength = FDCAN_DLC_BYTES_8;																		// 发送数据长度 
	TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// 设置错误状态指示 								
	TxHeader.BitRateSwitch = FDCAN_BRS_OFF;															// 不开启可变波特率 
	TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// 普通CAN格式 
	TxHeader.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;										// 用于发送事件FIFO控制
	TxHeader.MessageMarker = 0x00; 			// 用于复制到TX EVENT FIFO的消息Maker来识别消息状态，范围0到0xFF                
	
 	HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan3, &TxHeader, adata);
}

void M3508(RM3508_Type* mot, uint8_t aData[]){                    
	mot->Mechanical_Angle = aData[0] << 8 | aData[1];
	mot->RealSpeed = aData[2] << 8 | aData[3];           
	mot->RealCurrent = aData[4] << 8 | aData[5];
	mot->Super.temperature = aData[6];
	mot->Super.speed =  - mot->RealSpeed * 6.28f / 60.f / BRANDMAOREDUCTION;
	mot->Super.torque = - mot->RealCurrent * 20.f / 16384 * 0.3f * BRANDMAOREDUCTION / M3508REDUCTION;
	mot->Super.TimeStamp = xTaskGetTickCountFromISR();
	mot->Super.FrameCounter++;
}
void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t TxEventFifoITs)
{
	if(hfdcan == &hfdcan3){
		if((TxEventFifoITs & FDCAN_IT_TX_EVT_FIFO_NEW_DATA) != RESET){
			FDCAN_TxEventFifoTypeDef tx_event;
			HAL_FDCAN_GetTxEvent(&hfdcan3, &tx_event);
			if(tx_event.MessageMarker == 0x11){
				__NVIC_SystemReset();//reboot
			}
		}
	}
}
uint16_t mechanical_angle;
uint8_t buffmode;
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
 {
	if((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != RESET)
	{
		FDCAN_RxHeaderTypeDef RxHeader;
		uint8_t aData[8] = {0};
		uint32_t fill_level = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1);

		can_runtime_monitor_note_rx_fill(hfdcan, FDCAN_RX_FIFO1, fill_level);

		while(HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) > 0U){
			if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO1, &RxHeader, aData) != HAL_OK){
				break;
			}

			if(hfdcan == &hfdcan2){
			if(RxHeader.IsFilterMatchingFrame == 0){
				uint32_t now_tick = xTaskGetTickCountFromISR();
				switch(RxHeader.Identifier){
				//0->LEFT 1->RIGHT
				case 0x201:
				case 0x202:
				if(CanRxHeaderHasPayload(&RxHeader, 7U) &&
					RxHeader.Identifier - 0x201 >= 0 && RxHeader.Identifier - 0x201 <=1){
				M3508(&WheelMotor[RxHeader.Identifier - 0x201], aData);
				}
				break; 
				case SUPERCAP_STATE_CAN_ID:
				if(CanRxHeaderHasPayload(&RxHeader, SUPERCAP_FRAME_LEN)){
					SuperCapacityUpdateState(aData, now_tick);
				}
				break;
				case SUPERCAP_DBG_POWER_CAN_ID:
				if(CanRxHeaderHasPayload(&RxHeader, SUPERCAP_FRAME_LEN)){
					SuperCapacityUpdateDebugPower(aData, now_tick);
				}
				break;
				case SUPERCAP_DBG_CURRENT_LOOP_CAN_ID:
				if(CanRxHeaderHasPayload(&RxHeader, SUPERCAP_FRAME_LEN)){
					SuperCapacityUpdateDebugCurrentLoop(aData, now_tick);
				}
				break;
				case SUPERCAP_DBG_LEGACY_LOOP_CAN_ID:
				if(CanRxHeaderHasPayload(&RxHeader, SUPERCAP_FRAME_LEN)){
					SuperCapacityUpdateDebugLoop(aData, now_tick);
				}
				break;
				default:
					break;
				}
			}
		}
		else if(hfdcan == &hfdcan3){
			switch(RxHeader.Identifier){
				case 0x141:
				RxHeader.Identifier = 0x240;
				
				mechanical_angle = (uint16_t)(aData[6] | aData[7] << 8);//yaw轴
				break;
				case 0x142:
				RxHeader.Identifier = 0x240;
				break;
				case 0x2FF:
				chassisPose.pitch = ((int16_t)(aData[0] << 8) | aData[1]) / 166.f;
				chassisPose.roll = ((int16_t)(aData[2] << 8)| aData[3]) / 166.0f;
				chassisPose.yaw = ((int16_t)(aData[6] << 8 | aData[7])) / 100.0f;
				chassisPose.timestamp = xTaskGetTickCountFromISR();
				chassisPose.is_valid = 1U;
				gimbalPoseInfo.frame_counter++;
				gimbalPoseInfo.timestamp = chassisPose.timestamp;
				gimbalPoseInfo.valid = 1U;
				gimbalPoseInfo.pitch = chassisPose.pitch;
				gimbalPoseInfo.roll = chassisPose.roll;
				gimbalPoseInfo.yaw = chassisPose.yaw;
				break;
				case 0x1ff:
				buffmode = aData[0];
				break;
				case BOARD_AUTOAIM_TARGET_CAN_ID:
				AutoAimTargetInfoUpdateFromFrame(aData, FdcanDataLengthToBytes(RxHeader.DataLength));
				break;
				default:
				break;
			}
		}
		}
	}
	// else{
	// __NOP();
	// }
}
