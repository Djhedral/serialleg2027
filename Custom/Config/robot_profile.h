#ifndef ROBOT_PROFILE_H
#define ROBOT_PROFILE_H

#include <stdint.h>
#include "config.h"
#include "usart.h"

#define ROBOT_PROFILE_LEG_MODE_NUM 11U
#define ROBOT_PROFILE_HIP_MOTOR_NUM 4U

typedef enum {
    ROBOT_PROFILE_INFANTRY_3 = 3U,
    ROBOT_PROFILE_INFANTRY_4 = 4U,
    ROBOT_PROFILE_INFANTRY_7 = 7U,
} robot_profile_id_t;

typedef enum {
    ROBOT_PROFILE_SPRING_INPUT_LEG_LENGTH = 0U,
    ROBOT_PROFILE_SPRING_INPUT_SPRING_LENGTH = 1U,
} robot_profile_spring_input_t;

typedef struct {
    robot_profile_id_t id;
    uint8_t initial_mode;
    uint8_t infantry_id;
    const char *name;
    float hipmotor_offset[ROBOT_PROFILE_HIP_MOTOR_NUM];
    float th0offset;
    float leg_length[ROBOT_PROFILE_LEG_MODE_NUM];
    float four_rod[5];
    float five_rod_l[3];
    float spring_length[3];
    robot_profile_spring_input_t spring_input;
    float spring_force_poly[4];
    float spring_force_scale;
    float body_weight;
    uint32_t distance_uart_baud;
} robot_profile_t;

void RobotProfile_Init(void);
const robot_profile_t *RobotProfile_Get(void);
robot_profile_id_t RobotProfile_GetId(void);
float RobotProfile_GetBodyWeight(void);
uint8_t RobotProfile_IsSentry(void);
uint8_t RobotProfile_IsInfantry4(void);
UART_HandleTypeDef *RobotProfile_GetRefereeUart(void);
UART_HandleTypeDef *RobotProfile_GetDistanceUart(void);
HAL_StatusTypeDef RobotProfile_SaveId(robot_profile_id_t id);
void RobotProfile_DebugPoll(void);

extern volatile uint32_t robotProfileDebugRequestId;
extern volatile uint32_t robotProfileDebugStatus;

#endif
