#ifndef __DM8009_DRV_H__
#define __DM8009_DRV_H__
#include "main.h"
#include "fdcan.h"
#include "can_bsp.h"
#include "def_motor.h"
#include "bsp_dwt.h"
#define MIT_MODE 			0x000
#define POS_MODE			0x100
#define SPEED_MODE		0x200
#define mit_hfdcan hfdcan1
//以下是DM8009的参数，用其他电机需要更改下面参数
#define P_MIN -PI
#define P_MAX PI
#define V_MIN -45.0f
#define V_MAX 45.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -54.0f
#define T_MAX 54.0f


typedef struct 
{
	uint16_t id;
	uint16_t state;
	int p_int;
	int v_int;
	int t_int;
	uint64_t rx_timestamp_us;
	uint64_t last_rx_timestamp_us;
	uint32_t rx_period_us;
	float rx_freq_hz;

	float Tmos;
	float Tcoil;
}motor_fbpara_t;


typedef struct
{
	Motor Super;
	uint16_t mode;
	uint8_t CanDead;
	motor_fbpara_t para;
}Mit_Motor_t ;


typedef FDCAN_HandleTypeDef hcan_t;
extern void dm8009_fbdata(Mit_Motor_t *motor, uint8_t *rx_data,uint32_t data_len);


extern void enable_motor_mode(uint16_t motor_id, uint16_t mode_id);
extern void disable_motor_mode(uint16_t motor_id, uint16_t mode_id);

//关节电机
extern void mit_ctrl(uint16_t motor_id, float pos, float vel,float kp, float kd, float torq);
extern void pos_speed_ctrl(uint16_t motor_id, float pos, float vel);
extern void speed_ctrl(uint16_t motor_id, float _vel);


extern void joint_motor_init(Mit_Motor_t *motor,uint16_t id,uint16_t mode);

	
extern float Hex_To_Float(uint32_t *Byte,int num);//十六进制到浮点数
extern uint32_t FloatTohex(float HEX);//浮点数到十六进制转换

extern float uint_to_float(int x_int, float x_min, float x_max, int bits);
extern int float_to_uint(float x_float, float x_min, float x_max, int bits);
extern void DM_Mit_control(float torq1,float torq2,float torq3,float torq4);
#endif /* __DM4310_DRV_H__ */

