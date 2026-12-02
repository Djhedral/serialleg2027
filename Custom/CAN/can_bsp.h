#ifndef __CAN_BSP_H__
#define __CAN_BSP_H__
#include "main.h"
#include "fdcan.h"

void can_bsp_init(void);
void can_filter_init(void);
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len);
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint8_t *buf);
void can_runtime_monitor_poll(void);
void can_runtime_monitor_note_rx_fill(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo, uint32_t fill_level);
void can_runtime_monitor_note_tx_result(FDCAN_HandleTypeDef *hfdcan, uint8_t success);
void fdcan1_rx_callback(void);
void fdcan2_rx_callback(void);
void fdcan3_rx_callback(void);
uint16_t get_crc16(const uint8_t * data, uint32_t len);
#endif /* __CAN_BSP_H_ */

