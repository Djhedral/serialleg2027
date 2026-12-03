cmake_minimum_required(VERSION 3.16)
project(mpc_test VERSION 0.1.0 LANGUAGES C CXX)

# ============================================================================
# mpc_test —— TinyMPC 的 PC 端独立调试工程
#
# 目标：
#   * 完全不参与固件构建（烧录流程不受任何影响）；
#   * 算法源码直接引用上一级目录里的共享文件，不复制、不改动：
#       ../admm.cpp  ../tiny_wrapper.cpp
#   * PC 专属部分都在本目录内：
#       port/main.h            固件 bsp_dwt.h 需要的最小 main.h 桩
#       port/dwt_pc.c          DWT 计时的 PC 实现（复用固件真实 bsp_dwt.h 的声明）
#       generated/…            PC 侧数据工作区（codegen 生成，与固件数据分离）
#       tiny_test.cpp          仿真入口（替代固件 tiny_main.cpp 里的 main()）
#
# 目录约定（两种布局都自动识别，无需改 CMake）：
#   当前独立工作区：  D:\user\robomaster\code\tinympc\mpc_test
#   合并后：          D:\user\robomaster\code\serialleg2027\Custom\tinympc\mpc_test
# ============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_STANDARD 11)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# ---------------------------------------------------------------------------
# 路径解析
# ---------------------------------------------------------------------------
# 共享算法源码目录：本目录的上一级（admm.cpp / admm.hpp / types.hpp / tiny_wrapper.* 所在处）
set(TINYMPC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/..")

# 让 #include <tinympc/....hpp> 能工作：包含 tinympc/ 这级目录的父目录
#   独立工作区布局：mpc_test/../.. = D:\user\robomaster\code
#   合并后布局：    mpc_test/../.. = serialleg2027\Custom
set(TINYMPC_INCLUDE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")

# Eigen：需要同时满足 <Eigen/Eigen.h>（types.hpp 的写法）与 Eigen/Eigen/Core（其内部引用）
set(TINYMPC_EIGEN_ROOT "" CACHE PATH "包含 Eigen/Eigen.h 的目录（留空则自动探测）")
if(NOT TINYMPC_EIGEN_ROOT)
    set(_eigen_candidates
        "${CMAKE_CURRENT_SOURCE_DIR}/../../serialleg2027/Custom/include"  # 合并前：与固件工程并列
        "${CMAKE_CURRENT_SOURCE_DIR}/../../include"                        # 合并后：Custom/include
    )
    foreach(_candidate IN LISTS _eigen_candidates)
        if(EXISTS "${_candidate}/Eigen/Eigen.h" AND EXISTS "${_candidate}/Eigen/Eigen/Core")
            set(TINYMPC_EIGEN_ROOT "${_candidate}")
            break()
        endif()
    endforeach()
endif()
if(NOT TINYMPC_EIGEN_ROOT OR NOT EXISTS "${TINYMPC_EIGEN_ROOT}/Eigen/Eigen.h")
    message(FATAL_ERROR
        "找不到 Eigen。请用 -DTINYMPC_EIGEN_ROOT=<包含 Eigen/Eigen.h 的目录> 指定。\n"
        "已尝试：${_eigen_candidates}")
endif()

# 固件真实的 DWT 头（PC 直接复用声明，只提供 PC 实现）
set(TINYMPC_DWT_DIR "" CACHE PATH "包含固件 bsp_dwt.h 的目录（留空则自动探测）")
if(NOT TINYMPC_DWT_DIR)
    set(_dwt_candidates
        "${CMAKE_CURRENT_SOURCE_DIR}/../../serialleg2027/Custom/Drivers/DWT"  # 合并前
        "${CMAKE_CURRENT_SOURCE_DIR}/../../Drivers/DWT"                       # 合并后
    )
    foreach(_candidate IN LISTS _dwt_candidates)
        if(EXISTS "${_candidate}/bsp_dwt.h")
            set(TINYMPC_DWT_DIR "${_candidate}")
            break()
        endif()
    endforeach()
endif()
if(NOT TINYMPC_DWT_DIR OR NOT EXISTS "${TINYMPC_DWT_DIR}/bsp_dwt.h")
    message(FATAL_ERROR
        "找不到固件 bsp_dwt.h。请用 -DTINYMPC_DWT_DIR=<目录> 指定（其中需有 bsp_dwt.h）。\n"
        "已尝试：${_dwt_candidates}")
endif()

message(STATUS "[mpc_test] 算法源码目录 : ${TINYMPC_DIR}")
message(STATUS "[mpc_test] include 根     : ${TINYMPC_INCLUDE_ROOT}")
message(STATUS "[mpc_test] Eigen 根       : ${TINYMPC_EIGEN_ROOT}")
message(STATUS "[mpc_test] 固件 DWT 头    : ${TINYMPC_DWT_DIR}")

# ---------------------------------------------------------------------------
# 共享算法库（PC 版）
#   admm.cpp / tiny_wrapper.cpp：直接引用上一级共享源码，零复制、零修改
#   generated/tiny_data_workspace_pc.cpp：PC 专用数据（固件数据不参与 PC 构建，反之亦然）
#   port/dwt_pc.c：DWT 计时的 PC 实现
# ---------------------------------------------------------------------------
add_library(mpc_core STATIC
    "${TINYMPC_DIR}/admm.cpp"
    "${TINYMPC_DIR}/tiny_wrapper.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/generated/tiny_data_workspace_pc.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/port/dwt_pc.c"
)

target_include_directories(mpc_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/port"      # main.h 桩（必须排最前）
    "${TINYMPC_DWT_DIR}"                    # 固件 bsp_dwt.h（声明复用）
    "${TINYMPC_DIR}"                        # admm.hpp / types.hpp 同目录
    "${TINYMPC_INCLUDE_ROOT}"               # <tinympc/....hpp>
    "${TINYMPC_EIGEN_ROOT}"                 # <Eigen/Eigen.h>
    "${TINYMPC_EIGEN_ROOT}/Eigen"           # Eigen.h 内部的 <Eigen/Core>
)

# ---------------------------------------------------------------------------
# 仿真入口：tiny_test（对应固件 tinymain 逻辑的 PC 版本）
# ---------------------------------------------------------------------------
add_executable(tiny_test tiny_test.cpp)
target_link_libraries(tiny_test PRIVATE mpc_core)

set(TINYMPC_OUTPUT_DIR "${CMAKE_CURRENT_SOURCE_DIR}/output")
set_target_properties(tiny_test PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${TINYMPC_OUTPUT_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG "${TINYMPC_OUTPUT_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${TINYMPC_OUTPUT_DIR}/bin"
)
file(MAKE_DIRECTORY "${TINYMPC_OUTPUT_DIR}/bin")

if(MSVC)
    target_compile_options(mpc_core PRIVATE /W3)
else()
    target_compile_options(mpc_core PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()

# 一键运行：cmake --build . --target run_mpc_test
add_custom_target(run_mpc_test
    COMMAND "$<TARGET_FILE:tiny_test>"
    DEPENDS tiny_test
    WORKING_DIRECTORY "${TINYMPC_OUTPUT_DIR}"
    USES_TERMINAL
    COMMENT "运行 TinyMPC PC 仿真：tiny_test（无参数 = 默认 -100 目标、100 步）"
)
