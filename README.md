# serialleg2027

> 目标：把控制算法从 LQR 迁移到 MPC。

## 一、当前进度

### 1. 五连杆物理建模（planar5rod）

- [x] 五连杆物理建模文档梳理完成
- [x] 重写 `planar5rod.c`

调用逻辑：

```c
// 1. 初始化：填入各个机械数据
// 2. update()：更新实时位姿
// 3. pfr_forward_kinematic()：根据位姿计算 J 矩阵，
//    并按目标推力 / 扭矩算出关节电机输出，保存进结构体
// 4. 控制输出：从结构体中读取
```

### 2. MPC 库（TinyMPC）

- [x] MPC 库使用方法梳理完成

调用逻辑：

```c
// 1. 更新参数：用 tools/codegen.py 生成各参数矩阵
// 2. 从 output/cache.txt 复制格式化好的数据，粘贴到 workspace.cpp
// 3. TinyMpcInit()：初始化各 MPC 参数（待确认是否有调用限制）
// 4. set_xref(xref, 0)：传入 NHORIZON 长的 Xref，
//    通常整段用同一个目标值即可
// 5. Tinymain(x, u)：向前求解一步，此时 u[0] 就是当前时刻的输出控制量
```

> 可以离线调试看参数效果，具体方法见 `tinympc/mpc_test/README.md`。

## 二、下一步计划

- [ ] 到 `task_control_core.c` 查看原来 `lqr()` 的使用逻辑和位置，把对应部分接入已完成的 MPC（重点：各维数的对应关系）
- [ ] 确认原来 LQR 使用的 A / B / K 矩阵能否直接放进 codegen，用来生成 MPC 的参数矩阵
