/*
 ******************************************************************************
 * @file    tiny_wrapper.cpp
 * @brief   把 TinyMPC（C++/Eigen）包装成 C 风格的调用接口，方便 C 代码调用。
 *
 * 为什么要这一层：
 *   TinyMPC 本体是 C++（用了 Eigen 模板和 namespace），而固件主体是 C。
 *   这里用 extern "C" + 纯指针参数把它隔开，C 文件只要 include 头文件就能调，
 *   不用碰 C++ 语法，也不用把 Eigen 拖进 C 代码。
 *
 * 典型调用顺序（每拍）：
 *   set_x0(当前状态) → set_xref(参考轨迹) → [必要时 set_umin/umax] → call_tiny_solve()
 *   → get_u(输出) → 下发
 *
 * 注意两点：
 *   ① 所有 set_* 都是"按行优先把一维数组塞进矩阵"，所以外面传的数组要自己排好顺序；
 *   ② verbose 参数只是打印调试信息，正常传 0（真机上打印很贵）。
 *   【现状】本文件未参与固件编译；且 tiny_data_workspace.cpp 缺失（tiny_data_solver 无处定义），
 *   直接编译会链接失败。
 ******************************************************************************
 */
#include "tinympc/tiny_wrapper.hpp"

extern "C"
{
    extern void usb_printf(const char *format, ...);
    #define tiny_printf printf
    /* 写入起始状态：这是整个预测的起点，每拍必须最先调用。
       内部写的是 work->x 的第 0 列，长度 nx（= NSTATES = 9）。
       漏调用或写错顺序，后面的预测轨迹全错，但不会报错——只会"车行为怪异"。 */
    void set_x0(float *x0, int verbose)
    {
        for (int i = 0; i < tiny_data_solver.work->nx; i++)
        {
            tiny_data_solver.work->x(i, 0) = x0[i];
        }

        if (verbose != 0)
        {
            for (int i = 0; i < tiny_data_solver.work->nx; i++)
            {
                tiny_printf("set_x0 result:  %f\n", tiny_data_solver.work->x(i, 0));
            }
        }
    }

    /* 写入参考轨迹 Xref（形状 nx × N）。
       外部数组按"列优先"排：xref[j*nx + i] 表示第 j 步的第 i 个状态——这一点最容易填错，
       因为 C 语言习惯是行优先，而这里一个时间步内的所有状态是连续存放的。
       最常见的用法是 N 步都填同一组目标状态（定值跟踪）。 */
    void set_xref(float *xref, int verbose)
    {
        for (int j = 0; j < tiny_data_solver.work->N; j++)
        {
            for (int i = 0; i < tiny_data_solver.work->nx; i++)
            {
                tiny_data_solver.work->Xref(i, j) = xref[j * tiny_data_solver.work->nx + i];
            }
        }

        if (verbose != 0)
        {
            for (int j = 0; j < tiny_data_solver.work->N; j++)
            {
                for (int i = 0; i < tiny_data_solver.work->nx; i++)
                {
                    tiny_printf("set_xref result:  %f\n", tiny_data_solver.work->Xref(i, j));
                }
            }
        }
    }

    /* 写入输入参考 Uref（形状 nu × (N−1)）。
       一般填 0：表示"在满足跟踪的前提下尽量少用力"，解会更平顺；
       如果知道"维持这个状态需要多大扭矩"，填对了能减小稳态偏差。
       注意形参名沿用了 xref、打印信息也写的 "set_xref"，是从上面那段复制来的笔误，不影响功能。 */
    void set_uref(float *uref, int verbose)
    {
        for (int j = 0; j < tiny_data_solver.work->N - 1; j++)
        {
            for (int i = 0; i < tiny_data_solver.work->nu; i++)
            {
                tiny_data_solver.work->Uref(i, j) = uref[j * tiny_data_solver.work->nu + i];
            }
        }

        if (verbose != 0)
        {
            for (int j = 0; j < tiny_data_solver.work->N - 1; j++)
            {
                for (int i = 0; i < tiny_data_solver.work->nu; i++)
                {
                    tiny_printf("set_xref result:  %f\n", tiny_data_solver.work->Uref(i, j));
                }
            }
        }
    }

    /* 输入下界：每步 4 个数（负的力矩上限），长度 nu × (N−1)。
       上下界给反了（min > max）会让"夹紧"操作得到反常结果，求解器不报错但解会很怪。 */
    void set_umin(float *umin, int verbose)
    {
        for (int j = 0; j < tiny_data_solver.work->N - 1; j++)
        {
            for (int i = 0; i < tiny_data_solver.work->nu; i++)
            {
                tiny_data_solver.work->u_min(i, j) = umin[j * tiny_data_solver.work->nu + i];
            }
        }

        if (verbose != 0)
        {
            for (int j = 0; j < tiny_data_solver.work->N - 1; j++)
            {
                for (int i = 0; i < tiny_data_solver.work->nu; i++)
                {
                    tiny_printf("set_umin result:  %f\n", tiny_data_solver.work->u_min(i, j));
                }
            }
        }
    }

    /* 输入上界：每步 4 个数（正的力矩上限）。实际工程里通常取"当前转速下电机能出的力矩"，
       而不是电机铭牌上的峰值——转速高时可用力矩会明显下降。 */
    void set_umax(float *umax, int verbose)
    {
        for (int j = 0; j < tiny_data_solver.work->N - 1; j++)
        {
            for (int i = 0; i < tiny_data_solver.work->nu; i++)
            {
                tiny_data_solver.work->u_max(i, j) = umax[j * tiny_data_solver.work->nu + i];
            }
        }

        if (verbose != 0)
        {
            for (int j = 0; j < tiny_data_solver.work->N - 1; j++)
            {
                for (int i = 0; i < tiny_data_solver.work->nu; i++)
                {
                    tiny_printf("set_umax result:  %f\n", tiny_data_solver.work->u_max(i, j));
                }
            }
        }
    }

    /* 状态下界（每步 nx 个数，长度 nx × N）。用不到状态约束时可以不调，
       但记得把 settings 里的 en_state_bound 关掉，否则会拿未初始化的界去夹。 */
    void set_xmin(float *xmin, int verbose)
    {
        for (int j = 0; j < tiny_data_solver.work->N; j++)
        {
            for (int i = 0; i < tiny_data_solver.work->nx; i++)
            {
                tiny_data_solver.work->x_min(i, j) = xmin[j * tiny_data_solver.work->nx + i];
            }
        }

        if (verbose != 0)
        {
            for (int j = 0; j < tiny_data_solver.work->N; j++)
            {
                for (int i = 0; i < tiny_data_solver.work->nx; i++)
                {
                    tiny_printf("set_xmin result:  %f\n", tiny_data_solver.work->x_min(i, j));
                }
            }
        }
    }

    /* 状态上界（例如倾角上限、腿长行程上限），同上 */
    void set_xmax(float *xmax, int verbose)
    {
        for (int j = 0; j < tiny_data_solver.work->N; j++)
        {
            for (int i = 0; i < tiny_data_solver.work->nx; i++)
            {
                tiny_data_solver.work->x_max(i, j) = xmax[j * tiny_data_solver.work->nx + i];
            }
        }

        if (verbose != 0)
        {
            for (int j = 0; j < tiny_data_solver.work->N; j++)
            {
                for (int i = 0; i < tiny_data_solver.work->nx; i++)
                {
                    tiny_printf("set_xmax result:  %f\n", tiny_data_solver.work->x_max(i, j));
                }
            }
        }
    }

    /* 清空对偶变量（罚力）。
       什么时候用：模型/权重/约束发生较大变化后，如果还带着上一次的罚力，
       头几轮会朝错误方向偏。正常控制循环里不需要每拍清（清掉反而丧失热启动的优势）。 */
    void reset_dual_variables(int verbose)
    {
        tiny_data_solver.work->y = tiny_MatrixNuNhm1::Zero();
        tiny_data_solver.work->g = tiny_MatrixNxNh::Zero();

        if (verbose != 0)
        {
            //std::cout << "reset duals finished" << std::endl;
        }
    }

    /* 真正求解。内部会迭代若干轮，可能因为"没收敛/超时"提前返回；
       返回值这里被丢掉了——也就是说调用者拿不到"这次解到底靠不靠谱"的信息。
       如果要做工程化改造，第一件事就是把返回值传出去，并统计"未收敛次数"。 */
    void call_tiny_solve(int verbose)
    {
        tiny_solve(&tiny_data_solver);

        if (verbose != 0)
        {
            //std::cout << "tiny solve finished" << std::endl;
        }
    }

    /* 取整条预测状态轨迹（nx × N），主要用来调试/画图看"未来被预测成什么样"。
       用了 Eigen::Map 直接把外部数组当矩阵写，所以目标数组必须够大（nx*N 个 float）。 */
    void get_x(float *x_soln, int verbose)
    {

        Eigen::Map<tiny_MatrixNxNh>(x_soln, tiny_data_solver.work->x.rows(), tiny_data_solver.work->x.cols()) = tiny_data_solver.work->x;
        if (verbose != 0)
        {
            for (int i = 0; i < tiny_data_solver.work->N; i++)
            {
                for (int j = 0; j < tiny_data_solver.work->nx; j++) {
                    tiny_printf("x_soln:  %f\n", x_soln[i*tiny_data_solver.work->nx + j]);
                }
            }
        }
    }

    /* 取第一步输入 u[0]（这就是要下发给执行器的那 4 个数）。
       注意内部写死成 Eigen::Vector4f，说明这套代码只为"4 个输入"生成过；
       改 NINPUTS 必须同步改这里，否则会越界或只拷一部分。
       另外它只取第 0 步——这是 MPC 的关键习惯：只执行第一步，剩下的丢掉并下一拍重算。 */
    void get_u(float *u_soln, int verbose)
    {
        Eigen::Map<Eigen::Vector4f>(u_soln, tiny_data_solver.work->u.rows(), 1) = tiny_data_solver.work->u.col(0);

        if (verbose != 0)
        {
            for (int i = 0; i < tiny_data_solver.work->N - 1; i++)
            {
                tiny_printf("u_soln:  %f\n", u_soln[i]);
            }
        }
    }
}
