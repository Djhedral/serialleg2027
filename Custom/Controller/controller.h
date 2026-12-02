/*
 ******************************************************************************
 * @file    controller.h
 * @brief   控制层的"公共约定"：状态量的顺序、腿长档位的顺序、控制目标所在的全局结构体。
 *
 * 这个头文件本身不实现任何算法，但它的两个枚举是**全工程共用的下标约定**：
 * 数组下标按这里的顺序排，改了顺序会导致所有 K 矩阵、目标数组全部错位，
 * 而且不会报错，只会"车乱动"。改动前务必确认 task_control_core.c 与 Parameter 表同步。
 ******************************************************************************
 */
#ifndef _CONTROLLER_H_
#define _CONTROLLER_H_

#include "lqr.h"
#include "pid.h"
#include "config.h"
#include "QuaternionEKF.h"
#include "bsp_dwt.h"
/* 控制器用到的 10 个状态量，顺序就是 x[] 数组的下标，不能随意调换：
     TH0   左腿（或前腿）的腿摆角
     DTH0  上面那个摆角的变化速度
     TH1   另一条腿的摆角
     DTH1  它的变化速度
     VEL   车身前进速度（轮子跑多快）
     YAW   车身朝向角
     DYAW  朝向变化的快慢（转向角速度）
     PIT   车身俯仰角（前后点头）
     DPIT  俯仰的角速度
     INT   速度的积分量（用来消掉长期偏差） */
typedef enum {
	TH0 = 0,DTH0,TH1,DTH1,VEL,YAW,DYAW,PIT,DPIT,INT
} state_enum_t;
/* 腿长一共有 11 个"档位"，每个档位在机型表里对应一个目标腿长(m)：
     LOW/MID/HIGH  低、中、高三档常驻腿长
     SAFE          安全腿长（失能、异常保护时用）
     SLOPE         上坡姿态
     OVER          越障姿态
     STAGE2        二级台阶（连续上台阶的第二段）
     SHOOT_BUFF    飞坡/缓冲姿态
     FLY           腾空姿态
     JUMP_LAND     跳跃落地姿态
     CLIMB_STEP_PREPARE 上台阶准备
   LEG_MODE_NUM 只是"共几档"，必须排在最后，机型表里的 leg_length[] 就是按这个顺序填的 */
typedef enum {
	LOW = 0,MID,HIGH, SAFE, SLOPE,OVER,STAGE2,SHOOT_BUFF,FLY,JUMP_LAND,CLIMB_STEP_PREPARE,LEG_MODE_NUM
} leglength_enum_t;
/**
 * \brief 包含控制系统所有输入 
 */
typedef struct{
	float yaw_d, vel_d, yaww_d;   // 车头目标角、前进目标速度、转向目标角速度（给上层看的人话版本）
	float lqr_xd[LQR_NUM_STATE];	//lqr控制器目标值   —— 真正喂给 LQR 的 10 个期望状态，顺序同 state_enum_t
	float fb_lqr_xd[LQR_NUM_STATE];	//lqr控制器状态值   —— 调试用的"上一拍实际状态"镜像，不参与计算
	float leg_length_d[LEG_MODE_NUM];		//期望腿长   —— 每个腿长档位一个目标值(m)
	int16_t lock;                  // 是否锁定（锁定后拒绝某些模式切换/腿长切换）
	float leg_length_rc;           // 遥控器直接给出的腿长（拨轮微调用）
    leglength_enum_t leg_length_mode;   // 当前处于哪个腿长档位（下标进 leg_length_d[]）
}system_d_t;

/* 下面两个宏是"关节空间/工作空间"的索引习惯用法：
   HIP_TORQUE 指"给髋关节施加的扭矩"这一路，WHEEL_TORQUE 指"给轮子施加的扭矩"这一路，
   用在 motor_initialize / system_output 里选择输出通道 */
#define HIP_TORQUE   1
#define WHEEL_TORQUE 0
#define normal 0
#define special 1
extern system_d_t system_d;
extern lqr_t new_modle;
void SetLegLength(leglength_enum_t desire);
#endif
