/*
 * mpc_test/port/main.h —— PC 专用最小桩头。
 *
 * 为什么需要它：
 *   固件侧的 `Custom/Drivers/DWT/bsp_dwt.h` 第一行是 `#include "main.h"`，
 *   但 bsp_dwt.h 实际只用到了 <stdint.h> 里的 uint32_t/uint16_t，并不使用 main.h 的任何内容。
 *   PC 上没有 CubeMX 生成的 main.h，因此这里放一个最小桩，让固件那份真 bsp_dwt.h 能被 PC 编译器解析。
 *
 * 注意：
 *   1) 本文件只用于 PC 仿真（mpc_test），不参与固件编译；
 *   2) 不要把这个目录加进固件的 include 路径；
 *   3) 如果以后固件 bsp_dwt.h 真的开始依赖 main.h 里的类型，再按需向本桩补充声明。
 */
#ifndef MAIN_H
#define MAIN_H

#include <stdint.h>

#endif /* MAIN_H */
