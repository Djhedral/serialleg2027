/*
 ******************************************************************************
 * @file    planar5rod.h
 * @brief   五连杆腿的数据结构与接口声明（实现在 planar5rod.c）。
 *
 * 一句话理解这套腿：两个髋电机各带一根杆，一起决定"脚"落在哪里。
 * 控制上不谈电机角，而是谈两个更好理解的量：
 *     L0    腿长（脚离髋轴连线中点多远）
 *     phi0  摆角（腿相对竖直方向偏多少）
 * 这个结构体就是把"电机角 ↔ 脚坐标 ↔ 腿长/摆角 ↔ 雅可比矩阵"全缓存下来的地方，
 * 每个控制周期被 planar5rod.c 覆盖一次，别的模块只读结果（L0、phi0、Wheel_axis 等）。
 ******************************************************************************
 */
#ifndef _PLANAR_FIVE_ROD_H_
#define _PLANAR_FIVE_ROD_H_

#include "Custom/Math/Matrix/arm_matrix.h"
#include "Custom/Math/General/data_process.h"

 /* 工作空间（腿这一端）的两个分量下标：0 = 沿腿方向的推力，1 = 髋关节扭矩 */
#define LEG_FORCE  0    //工作空间索引(腿部杆向力)
#define HIP_TORQUE 1    //工作空间索引(髋电机扭矩)

/* 关节空间（电机这一端）的两个分量下标：0 = 前髋电机，1 = 后髋电机 */
#define HIP_TORQUE_FRONT 0  //关节空间索引(前髋电机扭矩)
#define HIP_TORQUE_BACK  1  //关节空间索引(后髋电机扭矩)
#define x_axis 0
#define y_axis 1
/**
 * \brief 五连杆控制结构体(VMC)
 */
typedef struct planar_five_rod_t {
    struct planar_four_rod_t {
        float length[4];  // 分别为 r1 r2 r3 r4
        float angle[2]; // 分别为th1 th2
    }four_rod;

    struct spring_t {
        float length[3], force, alphas; // 分别为 r1 r2
    }spring;

    float ex_length; // r5(延长部分的长度)
    float bias_angle; // r4 到 r5 的偏转角度
    float springforce;

    float Jacobian_buf[2][2]; // 雅可比矩阵副本
    matrix_t Jacobian; // 雅可比矩阵

    float target_force[2], motor_torque[2]; // 期望的腿部杆向力和髋关节扭矩
} planar_five_rod;



/**
 * \brief 五连杆初始化
 */
void pfr_init(struct planar_five_rod_t* pfr,
    float r1, float r2, float r3, float r4, float r5, float bias_angle,
    float s1, float s2, float s3, float force, float alphas);

/**
 * \brief 五连杆更新
 */
void pfr_angle_update(struct planar_five_rod_t* pfr, float th1, float th2);

/**
 * \brief 五连杆正运动学解算
 * \note phi1,phi4从电机反馈获得,解算得到xc, yc, L0, phi0
 */
void pfr_forward_kinematic(planar_five_rod_t* pfr);

///**
// * \brief 五连杆雅各比矩阵计算 
// */
//void pfr_get_jacobian(planar_five_rod_t * pfr);
//
#endif
