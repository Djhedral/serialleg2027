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

#include "config.h"
#include "arm_matrix.h"
#include "data_process.h"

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
typedef struct
{
    struct planar_four_rod_t
    {
      float l[5]; // 0->l 1->l1 2->l2 3->l3 4->l4 
      float th[5];// 1->th1 2->th2 3->th3 4->th4 0->unused 
      float th_[5]; //1->th1_dot 2->th2_dot 3->th3_dot 4->th4_dot 0->unused
      float aphla, beta;
      float x_c,y_c;
    }four_rod;

    float th[4]; //1->th1 2->th2 3->th3  三个杆的角度(rad)，th1/th2 是两个电机的角度
    float th_[4]; //1->th1_dot 2->th2_dot 3->th3_dot  对应的角速度(rad/s)
    float l[3];//l[0]->两电机间距  l[1]/l[2] 两根连杆的长度(m)
 
    float xc, yc, L0, phi0;   // 脚的位置(m)、腿长(m)、摆角(rad)。L0/phi0 是控制里真正用的两个量
    /**
     * \brief 五连杆运动学速度 
     */
	   float xc_v, yc_v, L0_v, phi0_w, phi2_w, L0_a; //相对车体的角速度
     /* xc_v/yc_v 脚的移动速度(m/s)；L0_v 腿长变化速度；phi0_w 摆角变化角速度；
        phi2_w / L0_a 目前没有被控制链读取，属于预留 */
     
    /** 
     * \brief 五连杆工作空间转换雅各比矩阵
     */
    float jacobian[4];  //[phi1_, phi4_] --> [L0_, phi0_]的转换矩阵J:   J = T * P
		float jacobian_[4]; //副本
    /* jacobian_ 是 J 的拷贝：求逆会覆盖输入，所以先用副本，保证 J 本身不被改坏 */
    float Tbuffer[4];   //[xc_, yc_]     --> [L0_, phi0_]的转换矩阵T:   [L0_, phi0_] = T * [xc_, yc_]    
    float Pbuffer[4];   //[phi1_, phi4_] --> [xc_, yc_]的转换矩阵P:     [xc_, yc_] = P * [phi1_, phi4_]
    float J_invbuffer[4]; //inv of jacbbian   J 的逆：反过来用，由"想让腿使多大力"求电机力矩
		float workspace[2];   // 临时缓冲区，当前没有使用
		
		 matrix_t P;          // 上面四个 float[4] 的 CMSIS-DSP 矩阵外壳（只是指针+行列数）
     matrix_t T;
		 matrix_t J;
		 matrix_t J_;//J的副本
		 matrix_t J_inv;
		//气弹簧
		float l_spring;        // 弹簧当前长度(m)
		float d_l_spring;      // 弹簧长度变化量（当前未被读取）
		float spring_length[3]; // 弹簧两段安装长度(m)，来自机型表
		float alpha_;          // 弹簧自由状态下的安装夹角(rad)，初始化时用余弦定理算出
		float torque_offset[2]; // 气弹簧顶出来的附加力矩，叠加到两台髋电机上
		float spring_force;    // 弹簧当前产生的力(N)
		//
		float force_virtual;   // 弹簧力折算成"等效腿力"(N)，直接参与腿的前馈
		float force_factor;    // 力缩放系数（当前未被读取，预留）
		float Wheel_axis[2];   // 轮轴位置(m)：软限位保护用它算左右轮轴高度差
		float phi0_degree;     // 摆角的角度值(deg)，方便调试观察
		//计算轮子坐标，用于fall2normal and over2normal
		float spring_v;        // 弹簧长度变化速度(m/s)
} planar_five_rod_t;

/**
 * \brief 五连杆初始化 
 */
void pfr_initialize(planar_five_rod_t * pfr);

/**
 * \brief 五连杆更新 
 */
void pfr_update(planar_five_rod_t * pfr, float leg_force, float hip_torque, \
                                         float* hip_torque_front, float* hip_torque_back);

/**
 * \brief 五连杆正运动学解算
 * \note phi1,phi4从电机反馈获得,解算得到xc, yc, L0, phi0
 */
void pfr_forward_kinematic(planar_five_rod_t * pfr);

/**
 * \brief 五连杆雅各比矩阵计算 
 */
void pfr_get_jacobian(planar_five_rod_t * pfr);

#endif
