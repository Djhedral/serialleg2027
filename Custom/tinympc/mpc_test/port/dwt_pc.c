/*
 * mpc_test/port/dwt_pc.c —— PC 侧 DWT 计时适配（替代固件 bsp_dwt.c）。
 *
 * 背景：
 *   admm.cpp 在 `extern "C"` 块内 `#include "bsp_dwt.h"`，并用
 *   `DWT_GetTimeline_ms()` 做单次求解 7.6ms 的超时保护。
 *   固件实现（Custom/Drivers/DWT/bsp_dwt.c）直接读 STM32 DWT 寄存器，PC 上不能链接，
 *   所以这里按同一份头文件（固件真实 bsp_dwt.h）提供 PC 实现：
 *   头文件复用、实现各归各的，声明永远不会漂移。
 *
 * 单位与固件一致：ms 为 float 浮点毫秒。
 * 时间源用 timespec_get(TIME_UTC)：分辨率足够判断 7.6ms 级超时，且不依赖第三方库。
 *
 * 注意：bsp_dwt.h 本身没有 extern "C" 保护，而 admm.cpp 是在 extern "C" 块里 include 它的，
 * 因此这里在 C++ 编译时也必须让声明/定义保持 C 链接，否则链接期找不到 DWT_GetTimeline_ms。
 */
#ifdef __cplusplus
extern "C" {
#endif
#include "bsp_dwt.h" /* 固件真头：Custom/Drivers/DWT/bsp_dwt.h */
#ifdef __cplusplus
}
#endif

#include <stdint.h>
#include <time.h>

static uint64_t pc_now_us(void)
{
    struct timespec ts;
    timespec_get(&ts, TIME_UTC);
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

#ifdef __cplusplus
extern "C" {
#endif

float DWT_GetTimeline_ms(void)
{
    return (float)pc_now_us() / 1000.0f;
}

float DWT_GetTimeline_s(void)
{
    return (float)pc_now_us() / 1000000.0f;
}

uint64_t DWT_GetTimeline_us(void)
{
    return pc_now_us();
}

void DWT_Init(uint32_t CPU_Freq_mHz)
{
    (void)CPU_Freq_mHz;
}

void DWT_Delay(float Delay)
{
    (void)Delay;
}

void DWT_SysTimeUpdate(void)
{
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    (void)cnt_last;
    return 0.0f;
}

double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    (void)cnt_last;
    return 0.0;
}

/* 头文件里 extern 的全局量；PC 侧给一个定义即可（目前无人读取）。 */
DWT_Time_t SysTime;

#ifdef __cplusplus
}
#endif
