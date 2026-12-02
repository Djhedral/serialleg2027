#ifndef _CAN_DRIVER_H_
#define _CAN_DRIVER_H_
#include <stdint.h>
#include "can_bsp.h"
/**
 * \brief CAN发送管理结构体 
 */
typedef struct 
{
    uint8_t   CANx;     //CAN总线标识(CAN1 ro CAN2)               
	uint32_t  stdid;    //CAN总线标识符            
	uint8_t   data[8];  //CAN通信帧待发送数据
} can_transmit_t;
#define Stdid_Board 0x100
#define Rst_ID 0x101
#define BOARD_AUTOAIM_TARGET_CAN_ID 0x317U
#define BOARD_AUTOAIM_TARGET_FRAME_LEN 8U
#define BOARD_AUTOAIM_TARGET_SOF 0x33U
#define BOARD_AUTOAIM_TARGET_EOF 0xEEU
#define GIMBAL_MODE_TOGGLE_CMD_0 0x5A
#define GIMBAL_MODE_TOGGLE_CMD_1 0xA5
#define GIMBAL_PC_MODE_2 0
#define GIMBAL_PC_MODE_1 1

typedef struct
{
	uint32_t frame_counter;
	uint32_t timestamp;
	uint8_t valid;
	uint8_t unlit_outpost_candidate;
	uint8_t enemy_id;
	float enemy_x;
	float enemy_y;
	uint8_t raw[BOARD_AUTOAIM_TARGET_FRAME_LEN];
} AutoAimTargetInfo;

typedef struct
{
	uint32_t frame_counter;
	uint32_t timestamp;
	uint8_t valid;
	float pitch;
	float roll;
	float yaw;
} GimbalPoseInfo;
/**
 * \brief CAN邮箱发送
 * \param[in] hcan CAN总线控制句柄
 * \param[in] std_id 目标节点标识符 
 * \param[in] aData 数据缓冲数组
 */ 
//void can_transmit(CAN_HandleTypeDef *hcan, uint32_t std_id, uint8_t aData[]);

/**
 * \brief CAN初始化启动,配置滤波器
 * \param[in] hcan CAN总线控制句柄
 */
//void can_initialize(CAN_HandleTypeDef *hcan);

/**
 * \brief 使能CAN接收等待中断
 * \param[in] hcan CAN总线控制句柄 
 */
//void can_receive_enable(CAN_HandleTypeDef *hcan);

void CAN_Send(int16_t Output1, int16_t Output2, int16_t Output3, int16_t Output4);

void M3508_CMD(float Output1_f, float Output2_f, uint16_t powerlimit, uint16_t Output4_f);
uint8_t ChassisPose_IsGimbalOnline(void);
uint8_t GimbalPoseInfo_GetSnapshot(GimbalPoseInfo *snapshot, uint32_t now_tick);
void ToggleGimbalPcMode(void);
void RstGimbal(void);
void RstGimbal_V(void);
uint8_t AutoAimTargetInfo_GetSnapshot(AutoAimTargetInfo *snapshot, uint32_t now_tick);
#endif
// ---------------------- End of File ---------------------- //
