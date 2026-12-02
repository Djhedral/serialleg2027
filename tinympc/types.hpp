/*
 ******************************************************************************
 * @file    types.hpp
 * @brief   TinyMPC 的数据结构定义（求解器本体在 admm.cpp）。
 *
 * 【这是 MPC，不是 LQR】一句话区别：
 *   LQR 每拍只算一次矩阵乘 u = K·x；
 *   MPC 每拍要"往后看 N 步、在约束内找一条最优的动作序列"，只执行第一步，
 *   下一拍再重算。所以它需要一堆额外的东西：预测时域、约束上下界、对偶变量、迭代状态。
 *
 * 这个文件里四个结构体分别装什么（照着读 admm.cpp 就顺了）：
 *   TinyCache     离线算好、只要模型/权重/rho 不变就不用重算的东西（最关键，决定能不能实时）
 *   TinySettings  求解器的旋钮：迭代次数、收敛容差、约束开关
 *   TinyWorkspace 每拍都要改的东西：当前状态、参考轨迹、预测轨迹、对偶变量、残差
 *   TinySolver    上面三个的打包
 *
 * 【重要】本文件属于 Custom/tinympc/，当前**没有参与固件编译**（工程里没有 .cpp，
 * 也没有任何 C 文件 include 它），是当年为上车准备的移植件，阅读价值大于运行价值。
 ******************************************************************************
 */
#pragma once

#include <Eigen/Eigen.h>

using namespace Eigen;


#ifdef __cplusplus
extern "C"
{
#endif
/* 问题规模（编译期写死，改规模必须重新生成 cache 和 data_workspace）：
     NSTATES   9   状态量个数（注意：和现在 LQR 用的 10 维状态不是一一对应，接之前要对齐）
     NINPUTS   4   输入个数（左/右轮力矩 + 左/右髋前馈力矩）
     NHORIZON  10  预测步数 N，即"往后看 10 步"；配合 1 ms 周期 = 看未来 10 ms
   时域 N 越大看得越远、越稳，但每拍的计算量线性增长。 */
//#define NSTATES 9
//#define NINPUTS 4
//#define NHORIZON 10      

#define NSTATES 1
#define NINPUTS 1
#define NHORIZON 10      
    /* 用单精度跑：M7 有 FPU，float 比 double 快一倍以上，而控制精度足够。
       若要在 PC 上做对照验证，可临时改成 double（注释里也提示了这一点）。 */
    typedef float tinytype;  // should be double if you want to generate code
    typedef Matrix<tinytype, Dynamic, Dynamic> tinyMatrix;
    typedef Matrix<tinytype, Dynamic, 1> tinyVector;

    typedef Matrix<tinytype, NSTATES, 1> tiny_VectorNx;
    typedef Matrix<tinytype, NINPUTS, 1> tiny_VectorNu;
    typedef Matrix<tinytype, NSTATES, NSTATES> tiny_MatrixNxNx;
    typedef Matrix<tinytype, NSTATES, NINPUTS> tiny_MatrixNxNu;
    typedef Matrix<tinytype, NINPUTS, NSTATES> tiny_MatrixNuNx;
    typedef Matrix<tinytype, NINPUTS, NINPUTS> tiny_MatrixNuNu;

    typedef Matrix<tinytype, NSTATES, NHORIZON> tiny_MatrixNxNh;       // Nu x Nh
    typedef Matrix<tinytype, NINPUTS, NHORIZON - 1> tiny_MatrixNuNhm1; // Nu x Nh-1

    /**
     * \brief 离线缓存：只在"模型 A、B / 权重 Q、R / 罚因子 rho"变化时才需要重算
     * \note 这四个量是 TinyMPC 能跑在 MCU 上的根本原因：
     *       把"无约束最优控制"的解提前算成固定增益，每拍只剩下矩阵乘法和限幅。
     *       rho   ：ADMM 的罚因子，越大收敛越快但越容易抖
     *       Kinf  ：无限时域的 LQR 增益（nu × nx），本质就是"没有约束时的最优反馈"
     *       Pinf  ：Riccati 方程的稳态解（nx × nx），用作终端代价，保证"看到 N 步以外也不乱来"
     *       Quu_inv：输入代价部分求逆（nu × nu），反向传播里反复用
     *       AmBKt ：(A − B·Kinf)ᵀ，反向传播递推用
     *       注意：腿长变化会改变 A/B，若要做"随腿长变化的 MPC"，这里就得准备多套并切换。
     */
    typedef struct
    {
        tinytype rho;
        tinyMatrix Kinf;       // nu x nx
        tinyMatrix Pinf;       // nx x nx
        tinyMatrix Quu_inv;    // nu x nu
        tinyMatrix AmBKt;      // nx x nx
    } TinyCache;

    /**
     * \brief 用户设置（求解器的旋钮）
     * \note abs_pri_tol / abs_dua_tol：原始残差与对偶残差的收敛门限，越小解越准、迭代越多
     *       max_iter                ：单次求解最多迭代多少轮（实时性保险的另一道闸）
     *       check_termination       ：每几轮检查一次收敛（每轮检查太浪费）
     *       en_input_bound / en_state_bound：是否启用输入/状态约束；
     *                                 两个都关掉时，求解结果就等于纯 LQR —— 这一点可以用来做等价性验证
     */
    typedef struct
    {
        tinytype abs_pri_tol;
        tinytype abs_dua_tol;
        int max_iter;
        int check_termination;
        int en_state_bound;
        int en_input_bound;
    } TinySettings;

    /**
     * Problem variables
     */
    typedef struct
    {
        int nx; // Number of states
        int nu; // Number of control inputs
        int N;  // Number of knotpoints in the horizon

        // State and input
        /* 预测轨迹与控制序列，都是"求解器内部维护的解"：
             x 的第 0 列永远是"当前实测状态"（由外面 set_x0 写进来），后面 N−1 列是预测值
             u 只有 N−1 列（最后一步不需要输入），每列 4 个数就是 4 个通道的力矩/力 */
        tinyMatrix x;    // nx x N
        tinyMatrix u;    // nu x N-1

        // Linear control cost terms
        /* ADMM 每轮都会改的"一次项"：把参考轨迹和对偶罚力折进代价里，
           于是"带约束的问题"被化归成"每轮解一个无约束问题"。
             q = −Q·Xref − rho·(vnew − g)
             r = −R·Uref − rho·(znew − y)
           其中 Xref/Uref 是"想要什么"，后面那项是"上一轮偏了多少、要补多少"。 */
        tinyMatrix q;    // nx x N
        tinyMatrix r;    // nu x N-1

        // Linear Riccati backward pass terms
        /* Riccati 反向传播的两个中间量（见 admm.cpp 的 backward_pass_grad）：
             d：每步的"前馈修正量"，forward_pass 里 u = −Kinf·x − d 就用到它
             p：代价向后传的协态，逐级递推回起点
           它们把"未来的代价"一路折算到"现在该怎么做"。 */
        tinyMatrix p;    // nx x N
        tinyMatrix d;    // nu x N-1

        // Auxiliary variables
        /* 分裂出来的"另一个我"：投影到可行域之后的轨迹。
             v/vnew：状态的可行版本      z/znew：输入的可行版本
           ADMM 的思路就是让"最优点" (x,u) 和"可行点" (v,z) 反复互相拉扯，最后重合。 */
        tinyMatrix v;    // nx x N
        tinyMatrix vnew; // nx x N
        tinyMatrix z;    // nu x N-1
        tinyMatrix znew; // nu x N-1

        // Dual variables
        /* 对偶变量（可以理解成"罚力"）：最优点和可行点差了多少，就往回补多少。
             g 对应状态约束，y 对应输入约束；每轮按差值累加，直到不再变化。 */
        tinyMatrix g;    // nx x N
        tinyMatrix y;    // nu x N-1



        // Q, R, A, B given by user
        /* 用户提供的"模型与权重"，都是对角/矩阵形式：
             Q：状态代价权重（只取对角，即不惩罚交叉项），元素越大越在乎那个状态
             R：输入代价权重（越大力越费钱），调大→更平顺、更省力，调小→更积极
             Adyn/Bdyn：离散化后的系统矩阵（A 是"状态自己怎么变"，B 是"输入怎么影响状态"）
           注意：这四个是"围绕某个工作点线性化"的结果，腿长/姿态离工作点太远就不准了。 */
        tinyVector Q;       // nx x 1
        tinyVector R;       // nu x 1
        tinyMatrix Adyn;    // nx x nx
        tinyMatrix Bdyn;    // nx x nu

        // State and input bounds
        /* 约束的上下界（每步都有一组，所以是矩阵）：
             状态约束：倾角不能超过多少、腿长行程范围
             输入约束：电机最大力矩 / 电流上限
           求解时只做"逐元素夹紧"，所以只支持这种"箱式约束"，
           不支持 A·x ≤ b 这种耦合约束（那是通用求解器的活）。 */
        tinyMatrix x_min;   // nx x N
        tinyMatrix x_max;   // nx x N
        tinyMatrix u_min;   // nu x N-1
        tinyMatrix u_max;   // nu x N-1

        // Reference trajectory to track for one horizon
        /* 参考轨迹：未来 N 步"希望状态/输入分别是什么"。
           Xref 的每一列就是一个时刻的期望状态（这就是常说的 x_ref）；
           最常见写法是 N 列填同一组目标值，也可以填规划器给出的一条路径。
           物理上要"做得到"：如果目标速度对应的前倾角没一起给进去，MPC 只能在目标之间妥协，
           表现就是稳态有偏差。Uref 一般填 0（表示"尽量少用力"）。 */
        tinyMatrix Xref;    // nx x N
        tinyMatrix Uref;    // nu x N-1

        // Temporaries
        /* 临时缓冲区，反向传播中复用，避免每轮在栈上反复申请 */
        tinyVector Qu;      // nu x 1


        
        // Variables for keeping track of solve status
        /* 求解过程的"体检数据"：
             primal_residual_* ：最优点和可行点还差多少（原始残差）
             dual_residual_*   ：罚力还在不在变（对偶残差）
             status            ：1=已收敛  11=未解出  12=超时（见 admm.cpp 的 tiny_solve）
             iter              ：这一拍实际迭代了多少轮，调试实时性时就盯它
           两个残差都小于容差才算收敛；通常跑几次后固定在 3~10 轮。 */
        tinytype primal_residual_state;
        tinytype primal_residual_input;
        tinytype dual_residual_state;
        tinytype dual_residual_input;
        int status;
        int iter;
    } TinyWorkspace;

    /**
     * \brief 求解器总入口：把"旋钮 + 离线缓存 + 每拍工作区"打包成一个对象
     * \note 使用流程（外面看到的样子）：
     *         1) 准备好 settings / cache / work，把 work 里的 A、B、Q、R、上下界、参考轨迹填好
     *         2) 每拍：写当前状态进 work->x 的第 0 列 → 调 tiny_solve() → 读 work->u 的第 0 列
     *       本仓库把这一步包装成了 C 接口（set_x0 / call_tiny_solve / get_u，见 tiny_wrapper.cpp）。
     */
    typedef struct
    {
        TinySettings *settings; // Problem settings   求解器旋钮（容差、迭代上限、约束开关）
        TinyCache *cache;       // Problem cache      离线缓存（Kinf/Pinf/Quu_inv/AmBKt），不随每拍变
        TinyWorkspace *work;    // Solver workspace   每拍都变：状态、参考、预测轨迹、对偶变量、残差
    } TinySolver;

#ifdef __cplusplus
}
#endif
