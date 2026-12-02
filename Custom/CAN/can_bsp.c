#include "can_bsp.h"
#include "task_general.h"

#define CAN_TX_REQUEST_ALL 0xFFFFFFFFU
#define CAN_TX_ERROR_RECOVER_THRESHOLD 128U
#define CAN_TX_FIFO_STUCK_POLLS 3U
#define CAN_RECOVER_COOLDOWN_TICKS pdMS_TO_TICKS(100U)

static HAL_StatusTypeDef can_configure_filter(FDCAN_HandleTypeDef *hfdcan);
static HAL_StatusTypeDef can_activate_notification(FDCAN_HandleTypeDef *hfdcan);
static can_runtime_monitor_t *can_runtime_monitor_select(const FDCAN_HandleTypeDef *hfdcan);
static void can_runtime_monitor_refresh_bus(FDCAN_HandleTypeDef *hfdcan, can_runtime_monitor_t *monitor);
static void can_runtime_monitor_recover_if_needed(FDCAN_HandleTypeDef *hfdcan, can_runtime_monitor_t *monitor);
static HAL_StatusTypeDef can_runtime_monitor_recover_bus(FDCAN_HandleTypeDef *hfdcan);
/**
************************************************************************
* @brief:      	can_bsp_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN 使能
************************************************************************
**/
void can_bsp_init(void)
{
	can_filter_init();
	HAL_FDCAN_Start(&hfdcan1);                               //开启FDCAN
	HAL_FDCAN_Start(&hfdcan2);
	HAL_FDCAN_Start(&hfdcan3);
	can_activate_notification(&hfdcan1);
	can_activate_notification(&hfdcan2);
	can_activate_notification(&hfdcan3);
}
/**
************************************************************************
* @brief:      	can_filter_init(void)
* @param:       void
* @retval:     	void
* @details:    	CAN滤波器初始化
************************************************************************
**/
void can_filter_init(void)
{
	FDCAN_FilterTypeDef fdcan_filter;
	
	fdcan_filter.IdType = FDCAN_STANDARD_ID;                       //标准ID
	fdcan_filter.FilterIndex = 0;                                  //滤波器索引                   
	fdcan_filter.FilterType = FDCAN_FILTER_RANGE;                  
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;           // route matches to FIFO0
	fdcan_filter.FilterID1 = 0x000;                               // standard ID range start
	fdcan_filter.FilterID2 = 0x410;           
	HAL_FDCAN_ConfigFilter(&hfdcan1,&fdcan_filter); 
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1; 
	fdcan_filter.FilterID1 = 0x200;                               //32位ID
	fdcan_filter.FilterID2 = 0x300;            
	HAL_FDCAN_ConfigFilter(&hfdcan2,&fdcan_filter);
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1; 
	fdcan_filter.FilterID1 = 0x140;                               //32位ID
	fdcan_filter.FilterID2 = 0x410;           
	HAL_FDCAN_ConfigFilter(&hfdcan3,&fdcan_filter); 
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);//reject all extid
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
	//HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);
}

static HAL_StatusTypeDef can_configure_filter(FDCAN_HandleTypeDef *hfdcan)
{
	FDCAN_FilterTypeDef fdcan_filter = {0};

	fdcan_filter.IdType = FDCAN_STANDARD_ID;
	fdcan_filter.FilterIndex = 0;
	fdcan_filter.FilterType = FDCAN_FILTER_RANGE;

	if (hfdcan == &hfdcan1) {
		fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
		fdcan_filter.FilterID1 = 0x000;
		fdcan_filter.FilterID2 = 0x410;
	} else if (hfdcan == &hfdcan2) {
		fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
		fdcan_filter.FilterID1 = 0x200;
		fdcan_filter.FilterID2 = 0x300;
	} else if (hfdcan == &hfdcan3) {
		fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
		fdcan_filter.FilterID1 = 0x140;
		fdcan_filter.FilterID2 = 0x410;
	} else {
		return HAL_ERROR;
	}

	if (HAL_FDCAN_ConfigFilter(hfdcan, &fdcan_filter) != HAL_OK) {
		return HAL_ERROR;
	}

	return HAL_FDCAN_ConfigGlobalFilter(hfdcan,
		FDCAN_REJECT,
		FDCAN_REJECT,
		FDCAN_FILTER_REMOTE,
		FDCAN_FILTER_REMOTE);
}

static HAL_StatusTypeDef can_activate_notification(FDCAN_HandleTypeDef *hfdcan)
{
	uint32_t notification;

	if (hfdcan == &hfdcan1) {
		notification = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF;
	} else if (hfdcan == &hfdcan2) {
		notification = FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_BUS_OFF;
	} else if (hfdcan == &hfdcan3) {
		notification = FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_BUS_OFF |
			FDCAN_IT_TX_EVT_FIFO_NEW_DATA;
	} else {
		return HAL_ERROR;
	}

	return HAL_FDCAN_ActivateNotification(hfdcan, notification, NULL);
}

static can_runtime_monitor_t *can_runtime_monitor_select(const FDCAN_HandleTypeDef *hfdcan)
{
	if (hfdcan == &hfdcan1) {
		return &RuntimeMonitor.fdcan1;
	}
	if (hfdcan == &hfdcan2) {
		return &RuntimeMonitor.fdcan2;
	}
	if (hfdcan == &hfdcan3) {
		return &RuntimeMonitor.fdcan3;
	}

	return NULL;
}

static void can_runtime_monitor_refresh_bus(FDCAN_HandleTypeDef *hfdcan, can_runtime_monitor_t *monitor)
{
	FDCAN_ProtocolStatusTypeDef protocol_status;
	FDCAN_ErrorCountersTypeDef error_counters;
	uint32_t fill_level;

	if (hfdcan == NULL || monitor == NULL) {
		return;
	}

	monitor->tx_fifo_capacity = hfdcan->Init.TxFifoQueueElmtsNbr;
	monitor->tx_fifo_free = HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);
	monitor->tx_fifo_used =
		(monitor->tx_fifo_capacity > monitor->tx_fifo_free) ?
		(monitor->tx_fifo_capacity - monitor->tx_fifo_free) : 0U;
	if (monitor->tx_fifo_capacity > 0U && monitor->tx_fifo_free == 0U) {
		if (monitor->tx_fifo_full_count < UINT32_MAX) {
			monitor->tx_fifo_full_count++;
		}
	} else {
		monitor->tx_fifo_full_count = 0U;
	}
	if ((monitor->tx_ok_count + monitor->tx_fail_count) == 0U ||
		monitor->tx_fifo_free < monitor->tx_fifo_min_free) {
		monitor->tx_fifo_min_free = monitor->tx_fifo_free;
	}

	monitor->rx_fifo0_capacity = hfdcan->Init.RxFifo0ElmtsNbr;
	if (monitor->rx_fifo0_capacity > 0U) {
		fill_level = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0);
		monitor->rx_fifo0_fill = fill_level;
		monitor->rx_fifo0_free =
			(monitor->rx_fifo0_capacity > fill_level) ?
			(monitor->rx_fifo0_capacity - fill_level) : 0U;
		if (fill_level > monitor->rx_fifo0_peak_fill) {
			monitor->rx_fifo0_peak_fill = fill_level;
		}
	} else {
		monitor->rx_fifo0_fill = 0U;
		monitor->rx_fifo0_free = 0U;
	}

	monitor->rx_fifo1_capacity = hfdcan->Init.RxFifo1ElmtsNbr;
	if (monitor->rx_fifo1_capacity > 0U) {
		fill_level = HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1);
		monitor->rx_fifo1_fill = fill_level;
		monitor->rx_fifo1_free =
			(monitor->rx_fifo1_capacity > fill_level) ?
			(monitor->rx_fifo1_capacity - fill_level) : 0U;
		if (fill_level > monitor->rx_fifo1_peak_fill) {
			monitor->rx_fifo1_peak_fill = fill_level;
		}
	} else {
		monitor->rx_fifo1_fill = 0U;
		monitor->rx_fifo1_free = 0U;
	}

	if (HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status) == HAL_OK) {
		monitor->last_error_code = protocol_status.LastErrorCode;
		monitor->data_last_error_code = protocol_status.DataLastErrorCode;
		monitor->activity = protocol_status.Activity;
		monitor->error_passive = protocol_status.ErrorPassive;
		monitor->warning = protocol_status.Warning;
		monitor->bus_off = protocol_status.BusOff;
	}

	if (HAL_FDCAN_GetErrorCounters(hfdcan, &error_counters) == HAL_OK) {
		monitor->tx_error_cnt = error_counters.TxErrorCnt;
		monitor->rx_error_cnt = error_counters.RxErrorCnt;
		monitor->rx_error_passive = error_counters.RxErrorPassive;
	}
}

void can_runtime_monitor_poll(void)
{
	can_runtime_monitor_refresh_bus(&hfdcan1, &RuntimeMonitor.fdcan1);
	can_runtime_monitor_refresh_bus(&hfdcan2, &RuntimeMonitor.fdcan2);
	can_runtime_monitor_refresh_bus(&hfdcan3, &RuntimeMonitor.fdcan3);
	can_runtime_monitor_recover_if_needed(&hfdcan1, &RuntimeMonitor.fdcan1);
	can_runtime_monitor_recover_if_needed(&hfdcan2, &RuntimeMonitor.fdcan2);
	can_runtime_monitor_recover_if_needed(&hfdcan3, &RuntimeMonitor.fdcan3);
}

static void can_runtime_monitor_recover_if_needed(FDCAN_HandleTypeDef *hfdcan, can_runtime_monitor_t *monitor)
{
	TickType_t now;
	uint8_t stuck_error;

	if (hfdcan == NULL || monitor == NULL) {
		return;
	}

	stuck_error =
		(monitor->tx_fifo_full_count >= CAN_TX_FIFO_STUCK_POLLS) &&
		((monitor->error_passive != 0U) ||
		 (monitor->warning != 0U) ||
		 (monitor->tx_error_cnt >= CAN_TX_ERROR_RECOVER_THRESHOLD));
	if (monitor->bus_off == 0U && stuck_error == 0U) {
		return;
	}

	now = xTaskGetTickCount();
	if (monitor->last_recover_tick != 0U &&
		(now - monitor->last_recover_tick) < CAN_RECOVER_COOLDOWN_TICKS) {
		return;
	}

	monitor->last_recover_tick = now;
	monitor->tx_fifo_full_count = 0U;

	if (can_runtime_monitor_recover_bus(hfdcan) == HAL_OK) {
		monitor->recover_count++;
	} else {
		monitor->recover_fail_count++;
	}

	can_runtime_monitor_refresh_bus(hfdcan, monitor);
}

static HAL_StatusTypeDef can_runtime_monitor_recover_bus(FDCAN_HandleTypeDef *hfdcan)
{
	if (hfdcan == &hfdcan1) {
		(void)HAL_FDCAN_AbortTxRequest(hfdcan, CAN_TX_REQUEST_ALL);
		(void)HAL_FDCAN_Stop(hfdcan);
		if (HAL_FDCAN_DeInit(hfdcan) != HAL_OK) {
			return HAL_ERROR;
		}
		MX_FDCAN1_Init();
	} else if (hfdcan == &hfdcan2) {
		(void)HAL_FDCAN_AbortTxRequest(hfdcan, CAN_TX_REQUEST_ALL);
		(void)HAL_FDCAN_Stop(hfdcan);
		if (HAL_FDCAN_DeInit(hfdcan) != HAL_OK) {
			return HAL_ERROR;
		}
		MX_FDCAN2_Init();
	} else if (hfdcan == &hfdcan3) {
		(void)HAL_FDCAN_AbortTxRequest(hfdcan, CAN_TX_REQUEST_ALL);
		(void)HAL_FDCAN_Stop(hfdcan);
		if (HAL_FDCAN_DeInit(hfdcan) != HAL_OK) {
			return HAL_ERROR;
		}
		MX_FDCAN3_Init();
	} else {
		return HAL_ERROR;
	}

	if (can_configure_filter(hfdcan) != HAL_OK) {
		return HAL_ERROR;
	}
	if (HAL_FDCAN_Start(hfdcan) != HAL_OK) {
		return HAL_ERROR;
	}

	return can_activate_notification(hfdcan);
}

void can_runtime_monitor_note_rx_fill(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo, uint32_t fill_level)
{
	can_runtime_monitor_t *monitor = can_runtime_monitor_select(hfdcan);

	if (monitor == NULL) {
		return;
	}

	if (rx_fifo == FDCAN_RX_FIFO0) {
		monitor->rx_fifo0_capacity = hfdcan->Init.RxFifo0ElmtsNbr;
		monitor->rx_fifo0_fill = fill_level;
		monitor->rx_fifo0_free =
			(monitor->rx_fifo0_capacity > fill_level) ?
			(monitor->rx_fifo0_capacity - fill_level) : 0U;
		if (fill_level > monitor->rx_fifo0_peak_fill) {
			monitor->rx_fifo0_peak_fill = fill_level;
		}
	} else {
		monitor->rx_fifo1_capacity = hfdcan->Init.RxFifo1ElmtsNbr;
		monitor->rx_fifo1_fill = fill_level;
		monitor->rx_fifo1_free =
			(monitor->rx_fifo1_capacity > fill_level) ?
			(monitor->rx_fifo1_capacity - fill_level) : 0U;
		if (fill_level > monitor->rx_fifo1_peak_fill) {
			monitor->rx_fifo1_peak_fill = fill_level;
		}
	}
}

void can_runtime_monitor_note_tx_result(FDCAN_HandleTypeDef *hfdcan, uint8_t success)
{
	can_runtime_monitor_t *monitor = can_runtime_monitor_select(hfdcan);

	if (monitor == NULL) {
		return;
	}

	if (success != 0U) {
		monitor->tx_ok_count++;
	} else {
		monitor->tx_fail_count++;
	}
	can_runtime_monitor_refresh_bus(hfdcan, monitor);
}
/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
* @param:       hfdcan：FDCAN句柄
* @param:       id：CAN设备ID
* @param:       data：发送的数据
* @param:       len：发送的数据长度
* @retval:     	void
* @details:    	发送数据
************************************************************************
**/
uint32_t Tx_Success_Count = 0; // 发送成功计数
uint32_t Tx_Error_Count = 0;   // 发送失败计数（丢包）
uint32_t Min_Free_Level = 32;
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{	
	FDCAN_TxHeaderTypeDef TxHeader;
	can_runtime_monitor_t *monitor = can_runtime_monitor_select(hfdcan);
	
  TxHeader.Identifier = id;
  TxHeader.IdType = FDCAN_STANDARD_ID;																// standard ID
  TxHeader.TxFrameType = FDCAN_DATA_FRAME;
//	if(len == 16)
//			TxHeader.DataLength = FDCAN_DLC_BYTES_16;
//	else if(len == 8)
//			TxHeader.DataLength = FDCAN_DLC_BYTES_8;
	//if(__STM32H7xx_CMSIS_DEVICE_VERSION_SUB2 == 0x04)
		TxHeader.DataLength = len;							// data length
	//else
		//TxHeader.DataLength = len << 16;
  TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;										// error state indicator
  TxHeader.BitRateSwitch = FDCAN_BRS_OFF;															// disable bit-rate switching
  TxHeader.FDFormat = FDCAN_CLASSIC_CAN;															// classic CAN frame
  TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;						// do not store TX event
  TxHeader.MessageMarker = 0x00; 	          
	
	uint32_t free_level = HAL_FDCAN_GetTxFifoFreeLevel(hfdcan);
	if (free_level < Min_Free_Level)
	{
		Min_Free_Level = free_level;
	}
	if (monitor != NULL)
	{
		monitor->tx_fifo_capacity = hfdcan->Init.TxFifoQueueElmtsNbr;
		monitor->tx_fifo_free = free_level;
		monitor->tx_fifo_used =
			(monitor->tx_fifo_capacity > free_level) ?
			(monitor->tx_fifo_capacity - free_level) : 0U;
		if ((monitor->tx_ok_count + monitor->tx_fail_count) == 0U ||
			free_level < monitor->tx_fifo_min_free)
		{
			monitor->tx_fifo_min_free = free_level;
		}
	}

  if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, data)!=HAL_OK)
	{
		Tx_Error_Count++;
		can_runtime_monitor_note_tx_result(hfdcan, 0U);
		return 0;
	}

	Tx_Success_Count++;
	can_runtime_monitor_note_tx_result(hfdcan, 1U);
	return 1;
}
/**
************************************************************************
* @brief:      	fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
* @param:       hfdcan：FDCAN句柄
* @param:       buf：接收数据缓存
* @retval:     	接收的数据长度
* @details:    	接收数据
************************************************************************
**/
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf)
{	
	FDCAN_RxHeaderTypeDef fdcan_RxHeader;
  if(HAL_FDCAN_GetRxMessage(hfdcan,FDCAN_RX_FIFO0, &fdcan_RxHeader, buf)!=HAL_OK)
		return 0;//接收数据
  return fdcan_RxHeader.DataLength>>16;	
}
/**
************************************************************************
* @brief:      	HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
* @param:       hfdcan；FDCAN句柄
* @param:       RxFifo0ITs：中断标志位
* @retval:     	void
* @details:    	HAL库的FDCAN中断回调函数
************************************************************************

************************************************************************
* @brief:      	fdcan_rx_callback(void)
* @param:       void
* @retval:     	void
* @details:    	供用户调用的接收弱函数
************************************************************************
**/
uint8_t rx_data1[8] = {0};
void fdcan1_rx_callback(void)
{
	fdcanx_receive(&hfdcan1, rx_data1);

}
uint8_t rx_data2[8] = {0};
void fdcan2_rx_callback(void)
{
	fdcanx_receive(&hfdcan2, rx_data2);
}
uint16_t CRC16_INIT = 0xffff;
const uint16_t CRC16_TABLE[256] = {
  0x0000, 0x1189, 0x2312, 0x329b, 0x4624, 0x57ad, 0x6536, 0x74bf, 0x8c48, 0x9dc1, 0xaf5a, 0xbed3,
  0xca6c, 0xdbe5, 0xe97e, 0xf8f7, 0x1081, 0x0108, 0x3393, 0x221a, 0x56a5, 0x472c, 0x75b7, 0x643e,
  0x9cc9, 0x8d40, 0xbfdb, 0xae52, 0xdaed, 0xcb64, 0xf9ff, 0xe876, 0x2102, 0x308b, 0x0210, 0x1399,
  0x6726, 0x76af, 0x4434, 0x55bd, 0xad4a, 0xbcc3, 0x8e58, 0x9fd1, 0xeb6e, 0xfae7, 0xc87c, 0xd9f5,
  0x3183, 0x200a, 0x1291, 0x0318, 0x77a7, 0x662e, 0x54b5, 0x453c, 0xbdcb, 0xac42, 0x9ed9, 0x8f50,
  0xfbef, 0xea66, 0xd8fd, 0xc974, 0x4204, 0x538d, 0x6116, 0x709f, 0x0420, 0x15a9, 0x2732, 0x36bb,
  0xce4c, 0xdfc5, 0xed5e, 0xfcd7, 0x8868, 0x99e1, 0xab7a, 0xbaf3, 0x5285, 0x430c, 0x7197, 0x601e,
  0x14a1, 0x0528, 0x37b3, 0x263a, 0xdecd, 0xcf44, 0xfddf, 0xec56, 0x98e9, 0x8960, 0xbbfb, 0xaa72,
  0x6306, 0x728f, 0x4014, 0x519d, 0x2522, 0x34ab, 0x0630, 0x17b9, 0xef4e, 0xfec7, 0xcc5c, 0xddd5,
  0xa96a, 0xb8e3, 0x8a78, 0x9bf1, 0x7387, 0x620e, 0x5095, 0x411c, 0x35a3, 0x242a, 0x16b1, 0x0738,
  0xffcf, 0xee46, 0xdcdd, 0xcd54, 0xb9eb, 0xa862, 0x9af9, 0x8b70, 0x8408, 0x9581, 0xa71a, 0xb693,
  0xc22c, 0xd3a5, 0xe13e, 0xf0b7, 0x0840, 0x19c9, 0x2b52, 0x3adb, 0x4e64, 0x5fed, 0x6d76, 0x7cff,
  0x9489, 0x8500, 0xb79b, 0xa612, 0xd2ad, 0xc324, 0xf1bf, 0xe036, 0x18c1, 0x0948, 0x3bd3, 0x2a5a,
  0x5ee5, 0x4f6c, 0x7df7, 0x6c7e, 0xa50a, 0xb483, 0x8618, 0x9791, 0xe32e, 0xf2a7, 0xc03c, 0xd1b5,
  0x2942, 0x38cb, 0x0a50, 0x1bd9, 0x6f66, 0x7eef, 0x4c74, 0x5dfd, 0xb58b, 0xa402, 0x9699, 0x8710,
  0xf3af, 0xe226, 0xd0bd, 0xc134, 0x39c3, 0x284a, 0x1ad1, 0x0b58, 0x7fe7, 0x6e6e, 0x5cf5, 0x4d7c,
  0xc60c, 0xd785, 0xe51e, 0xf497, 0x8028, 0x91a1, 0xa33a, 0xb2b3, 0x4a44, 0x5bcd, 0x6956, 0x78df,
  0x0c60, 0x1de9, 0x2f72, 0x3efb, 0xd68d, 0xc704, 0xf59f, 0xe416, 0x90a9, 0x8120, 0xb3bb, 0xa232,
  0x5ac5, 0x4b4c, 0x79d7, 0x685e, 0x1ce1, 0x0d68, 0x3ff3, 0x2e7a, 0xe70e, 0xf687, 0xc41c, 0xd595,
  0xa12a, 0xb0a3, 0x8238, 0x93b1, 0x6b46, 0x7acf, 0x4854, 0x59dd, 0x2d62, 0x3ceb, 0x0e70, 0x1ff9,
  0xf78f, 0xe606, 0xd49d, 0xc514, 0xb1ab, 0xa022, 0x92b9, 0x8330, 0x7bc7, 0x6a4e, 0x58d5, 0x495c,
  0x3de3, 0x2c6a, 0x1ef1, 0x0f78};



uint16_t get_crc16(const uint8_t * data, uint32_t len)
{
  uint16_t crc16 = CRC16_INIT;
  uint8_t byte;
  uint8_t i;

  while (len--) {
    byte = *data++;
    i = (crc16 ^ byte) & 0x00ff;
    crc16 = (crc16 >> 8) ^ CRC16_TABLE[i];
  }

  return crc16;
}

uint8_t check_crc16(const uint8_t * data, uint32_t len)
{
  uint16_t crc16 = (data[len - 1] << 8) | data[len - 2];
  return get_crc16(data, len - 2) == crc16;
}
