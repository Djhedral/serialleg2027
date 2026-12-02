/*
 ******************************************************************************
 * @file    admm.cpp
 * @brief   TinyMPC 求解器的实现：用"Riccati + ADMM"解带箱约束的最优控制问题。
 *
 * 背景用一句话说清：
 *   每 1 ms 要回答一个题——"未来 10 步，4 个通道各给多少，代价最小且不越界？"
 *   这题的解析解只在"没有约束"时存在（就是 LQR）。有约束就没法一步算完，
 *   只能用迭代法逼近；TinyMPC 选的是 ADMM，因为它每一轮只要小矩阵乘法 + 取 max/min，
 *   在 M7 上 float 也能做到毫秒级。
 *
 * 一轮迭代在干什么（对应下面几个函数）：
 *   forward_pass        用当前增益滚出一条"理想轨迹"（不管约束）
 *   update_slack        把这条轨迹硬夹到约束范围里，得到"可行轨迹"
 *   update_dual         两者差多少，记成罚力（对偶变量）
 *   update_linear_cost  把罚力和参考轨迹折进代价一次项
 *   backward_pass_grad  用更新后的代价再做一次反向递推，得到下一轮的增益修正
 *   termination_condition 两个残差都小了就收工
 *
 * 【实时性设计】循环里带一个 7.6 ms 的超时判断：到点不管收没收敛都返回，
 * 用"目前最好的解"继续控制——宁可次优，也不能让控制周期被卡住。
 *
 * 【使用前注意】本文件属于 Custom/tinympc/，当前没有参与固件编译；
 * 且 tiny_data_workspace.cpp（定义 tiny_data_solver 的那个文件）在仓库里缺失，
 * 真要启用还得先把它补上（或用 TinyMPC 的代码生成器重新生成）。
 ******************************************************************************
 */
#include "admm.hpp"

#define DEBUG_MODULE "TINYALG"

extern "C"
{

    static float startTime;   // 本次求解的起始时间（ms），用于超时判断
    #include "bsp_dwt.h"
    /* 反向传播：从最后一步往前推，算出"前馈修正 d"和"协态 p"。
       两个式子的含义（不用推导，知道在干什么就行）：
         d[i] = Quu_inv·(Bᵀ·p[i+1] + r[i])
                → 这一拍输入该怎么偏移，才能把未来的代价折算回来
         p[i] = q[i] + AmBKt·p[i+1] − Kinfᵀ·r[i]
                → 协态逐级递推：把"后面几步的代价"一直折算到当前这一步
       注意方向是 i 从 N−2 递减到 0，所以叫"反向"。
       另外它  用的是缓存里的 Kinf/Pinf，所以模型或权重变了必须重算缓存。 */
    void backward_pass_grad(TinySolver *solver)
    {
        for (int i = solver->work->N - 2; i >= 0; i--)
        {
            (solver->work->d.col(i)).noalias() = solver->cache->Quu_inv * (solver->work->Bdyn.transpose() * solver->work->p.col(i + 1) + solver->work->r.col(i));
            (solver->work->p.col(i)).noalias() = solver->work->q.col(i) + solver->cache->AmBKt.lazyProduct(solver->work->p.col(i + 1)) - (solver->cache->Kinf.transpose()).lazyProduct(solver->work->r.col(i)); 
        }
    }

    /* 前向滚一遍：拿"线性反馈 + 前馈修正"生成整条预测轨迹。
         u[i] = −Kinf·x[i] − d[i]      ← 这就是"无约束最优控制"的闭式解
         x[i+1] = A·x[i] + B·u[i]      ← 用模型把下一拍状态推出来
       起点 x[0] 必须由外界先写好（当前实测状态），否则整条轨迹都是错的。
       这里不管约束——越界由 update_slack 那一拍去夹。 */
    void forward_pass(TinySolver *solver)
    {
        for (int i = 0; i < solver->work->N - 1; i++)
        {
            (solver->work->u.col(i)).noalias() = -solver->cache->Kinf.lazyProduct(solver->work->x.col(i)) - solver->work->d.col(i);
            // solver->work->u.col(i) << .001, .02, .3, 4;
            // DEBUG_PRINT("u(0): %f\n", solver->work->u.col(0)(0));
            // multAdyn(solver->Ax->cache.Adyn, solver->work->x.col(i));
            (solver->work->x.col(i + 1)).noalias() = solver->work->Adyn.lazyProduct(solver->work->x.col(i)) + solver->work->Bdyn.lazyProduct(solver->work->u.col(i));
        }
    }

    /* 把"理想轨迹"夹进可行域——整个求解过程里，约束只在这一步生效。
       步骤：先加上罚力（u+y、x+g），再逐元素夹到上下界：
         znew = clamp(u + y, u_min, u_max)    输入（力矩上限等）
         vnew = clamp(x + g, x_min, x_max)    状态（倾角、腿长范围等）
       cwiseMax/ cwiseMin 就是 Eigen 的"逐元素取大/取小"，所以只支持箱式约束。
       注意 settings 里两个 en_*_bound 是开关：关掉就等于"没有约束"，
       此时结果应当与纯 LQR 一致（可用来做等价性验证）。 */
    void update_slack(TinySolver *solver)
    {
        solver->work->znew = solver->work->u + solver->work->y;
        solver->work->vnew = solver->work->x + solver->work->g;

        // Box constraints on input
        if (solver->settings->en_input_bound)
        {
            solver->work->znew = solver->work->u_max.cwiseMin(solver->work->u_min.cwiseMax(solver->work->znew));
        }

        // Box constraints on state
        if (solver->settings->en_state_bound)
        {
            solver->work->vnew = solver->work->x_max.cwiseMin(solver->work->x_min.cwiseMax(solver->work->vnew));
        }
    }

    /* 罚力更新（ADMM 的对偶上升步），两行就是全部：
         y += u − znew     输入的"理想值"和"夹完后的值"差多少，就积累多少罚力
         g += x − vnew     状态同理
       直觉：约束把解拉回来了，罚力就记住"这里被拉回多少"，下一轮把理想解往可行方向推。
       收敛时 x≈vnew、u≈znew，罚力不再变化，两个解重合。 */
    void update_dual(TinySolver *solver)
    {
        solver->work->y = solver->work->y + solver->work->u - solver->work->znew;
        solver->work->g = solver->work->g + solver->work->x - solver->work->vnew;
    }

    /* 把"参考轨迹 + 罚力"折进代价的一次项，供下一轮反向传播使用：
         r = −R∘Uref − rho·(znew − y)                      输入侧
         q = −Q∘Xref − rho·(vnew − g)                      状态侧
         p[:,N−1] = −Pinf·Xref[:,N−1] − rho·(vnew−g)[:,N−1]  终端
       两部分含义：
         −R∘Uref / −Q∘Xref   是"我想去哪"（参考轨迹）
         −rho·(可行解 − 罚力) 是"上一轮被约束拉回多少、这轮要补回来"
       rho 越大，约束的"话语权"越强（收敛快但容易抖）；越小越接近无约束解（慢但稳）。 */
    void update_linear_cost(TinySolver *solver)
    {
        solver->work->r = -(solver->work->Uref.array().colwise() * solver->work->R.array()); // Uref = 0 so commented out for speed up. Need to uncomment if using Uref
        (solver->work->r).noalias() -= solver->cache->rho * (solver->work->znew - solver->work->y);
        solver->work->q = -(solver->work->Xref.array().colwise() * solver->work->Q.array());
        (solver->work->q).noalias() -= solver->cache->rho * (solver->work->vnew - solver->work->g);
        solver->work->p.col(solver->work->N - 1) = -(solver->work->Xref.col(solver->work->N - 1).transpose().lazyProduct(solver->cache->Pinf));
        (solver->work->p.col(solver->work->N - 1)).noalias() -= solver->cache->rho * (solver->work->vnew.col(solver->work->N - 1) - solver->work->g.col(solver->work->N - 1));
    }

    /* 收敛判据：两类残差都要够小才算解出来。
         原始残差 primal：理想解与可行解还差多少     → max|x−vnew|、max|u−znew|
         对偶残差 dual  ：罚力还在不在变化           → rho·max|v−vnew|、rho·max|z−znew|
       两个门限来自 settings（abs_pri_tol / abs_dua_tol），实际工程里一般取 1e-2~1e-3 量级；
       取太小会为了最后一点点精度多迭代很多轮，得不偿失。
       为了省时间，只在 iter % check_termination == 0 时检查（不是每轮都算）。 */
    bool termination_condition(TinySolver *solver)
    {
        if (solver->work->iter % solver->settings->check_termination == 0)
        {
            solver->work->primal_residual_state = (solver->work->x - solver->work->vnew).cwiseAbs().maxCoeff();
            solver->work->dual_residual_state = ((solver->work->v - solver->work->vnew).cwiseAbs().maxCoeff()) * solver->cache->rho;
            solver->work->primal_residual_input = (solver->work->u - solver->work->znew).cwiseAbs().maxCoeff();
            solver->work->dual_residual_input = ((solver->work->z - solver->work->znew).cwiseAbs().maxCoeff()) * solver->cache->rho;

            if (solver->work->primal_residual_state < solver->settings->abs_pri_tol &&
                solver->work->primal_residual_input < solver->settings->abs_pri_tol &&
                solver->work->dual_residual_state < solver->settings->abs_dua_tol &&
                solver->work->dual_residual_input < solver->settings->abs_dua_tol)
            {
                return true;                 
            }
        }
        return false;
    }

    /* 主循环：把上面几步串起来反复迭代，直到收敛或超时。
       循环内的顺序不能随便换，它对应 ADMM 的标准流程：
         ① forward_pass        先用当前增益滚一条理想轨迹（无约束）
         ② update_slack        夹进约束，得到可行轨迹
         ③ update_dual         累计罚力
         ④ update_linear_cost  把罚力折进代价
         ⑤ 检查收敛            → 收敛就 return 0
         ⑥ 记录这一轮的可行解    （下一轮算残差要用）
         ⑦ backward_pass_grad  用新代价重算增益修正，供下一轮 ① 使用
       注意：第一轮进入 ① 时用的 d 来自"初始化阶段已经做过的一次反向传播"，
       所以循环体本身是先前向、后反向的。
       返回值：0 = 收敛；1 = 迭代用完或超时（此时 work->u 仍是可用解，只是不保证最优）。 */
    int tiny_solve(TinySolver *solver)
    {
        // Initialize variables
        solver->work->status = 11; // TINY_UNSOLVED
        solver->work->iter = 0;
        startTime = DWT_GetTimeline_ms();
        for (int i = 0; i < solver->settings->max_iter; i++)
        {
            // Solve linear system with Riccati and roll out to get new trajectory
            forward_pass(solver);

            // Project slack variables into feasible domain
            update_slack(solver);

            // Compute next iteration of dual variables
            update_dual(solver);

            // Update linear control cost terms using reference trajectory, duals, and slack variables
            update_linear_cost(solver);

            // Check for whether cost is ~minimized~ by calculating residuals
            if (termination_condition(solver)) {
                solver->work->status = 1; // TINY_SOLVED
                return 0;
            }

            // Save previous slack variables
            solver->work->v = solver->work->vnew;
            solver->work->z = solver->work->znew;

            backward_pass_grad(solver);

            solver->work->iter += 1;

            if(DWT_GetTimeline_ms() - startTime > 7.6f){
                solver->work->status = 12; // TINY_TIMED_OUT
                return 1;
            }
        }
        return 1;
    }

} /* extern "C" */