/*
 ******************************************************************************
 * @file    admm.hpp
 * @brief   TinyMPC 求解器的函数声明（实现在 admm.cpp）。
 *
 * 这里一共 8 个函数，正好构成"一轮 ADMM 迭代"的流水线，读 admm.cpp 时按这个顺序看：
 *
 *   backward_pass_grad   无约束部分的"反向"：从终点往前递推，算出前馈修正 d 和协态 p
 *   forward_pass         无约束部分的"前向"：用 u = −Kinf·x − d 滚出一条预测轨迹
 *   update_slack         把轨迹夹进约束范围（唯一和"约束"相关的步骤）
 *   update_dual          罚力更新：最优点和可行点差多少就补多少
 *   update_linear_cost   把参考轨迹和罚力折进代价一次项（下一轮反向传播要用）
 *   termination_condition 看两个残差是否都足够小，够了就停
 *   tiny_solve           把上面几步串成一个 for 循环，并加超时保护
 *
 * 一句话理解整体思路：
 *   把"带约束的最优控制"拆成【无约束最优（有解析解，靠 Riccati）】+【夹到边界（取 max/min）】，
 *   两者不一致的地方用对偶变量一点点推回去，迭代到一致为止。
 ******************************************************************************
 */
#pragma once

#include "types.hpp"

#ifdef __cplusplus
extern "C"
{
#endif

    /* 主入口：迭代求解，返回 0 表示收敛，1 表示没收敛/超时（此时 u 仍然可用，只是非最优） */
    int tiny_solve(TinySolver *solver);

    /* 下面六个是 ADMM 的各个子步骤，正常只由 tiny_solve 调用，
       单独拿出来是为了调试（可以在某一轮结束后打断点看中间量） */
    void update_primal(TinySolver *solver);
    void backward_pass_grad(TinySolver *solver);
    void forward_pass(TinySolver *solver);
    void update_slack(TinySolver *solver);
    void update_dual(TinySolver *solver);
    void update_linear_cost(TinySolver *solver);
    bool termination_condition(TinySolver *solver);

#ifdef __cplusplus
}
#endif