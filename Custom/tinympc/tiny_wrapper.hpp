/*
 ******************************************************************************
 * @file    tiny_wrapper.hpp
 * @brief   TinyMPC 的 C 接口声明（实现在 tiny_wrapper.cpp），供 C 代码调用。
 *
 * 这一层存在的意义：把 C++/Eigen 藏在 .cpp 里，C 文件只看到 10 个普通函数。
 *
 * 每拍的推荐调用顺序：
 *     set_x0()            当前状态（必调，否则从前一拍的状态开始推）
 *     set_xref()          参考轨迹（必调，目标变了就要更新）
 *     set_umin/set_umax() 力矩约束（转速变了、或换模式时才需要更新）
 *     set_xmin/set_xmax() 状态约束（可选，配套 settings.en_state_bound）
 *     call_tiny_solve()   求解
 *     get_u()             取 u[0] 下发
 * reset_dual_variables() 只在"模型/约束大改"时调，正常循环不用。
 *
 * 所有函数的 verbose 参数只控制打印，实车上必须传 0。
 ******************************************************************************
 */
#pragma once


#include <tinympc/admm.hpp>
#include <tinympc/tiny_data_workspace.hpp>


#ifdef __cplusplus
extern "C"
{
#endif

    void set_x0(float *x0, int verbose);
    void set_xref(float *xref, int verbose);
    void set_uref(float *uref, int verbose);
    void set_umin(float *umin, int verbose);
    void set_umax(float *umax, int verbose);
    void set_xmin(float *xmin, int verbose);
    void set_xmax(float *xmax, int verbose);
    void reset_dual_variables(int verbose);
    void call_tiny_solve(int verbose);
    void get_x(float *x_soln, int verbose);
    void get_u(float *u_soln, int verbose);

#ifdef __cplusplus
}
#endif