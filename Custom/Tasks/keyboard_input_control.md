# 键盘输入控制逻辑说明

本文档记录当前控制逻辑里 PC 键盘和鼠标输入的用途。对应代码主要在：

- `Custom/Drivers/RC/remote_control.c`：解析遥控器回传的键盘、鼠标数据。
- `Custom/Tasks/Src/task_decision_state.c`：把按键边沿和组合按键转成状态机事件或动作队列。
- `Custom/Tasks/Src/task_decision_input.c`：把键盘方向输入转成底盘速度、腿长和旋转目标。

## 生效条件

键盘数据只在右拨杆处于下档 `RC_SW_DOWN` 时进入 PC 控制链路。`remote_control.c` 会在该条件下更新 `rcCmdData.PCKeyBoard`、鼠标左右键；`state_machine_update()` 再把它们复制到 `StateMachine`。

右拨杆中档 `RC_SW_MID` 是普通遥控控制；右拨杆上档 `RC_SW_UP` 会进入/保持保护或倒地相关状态。下面的键盘说明默认都指右拨杆下档 PC 模式。

## 单键功能

| 按键 | 触发方式 | 功能 |
| --- | --- | --- |
| `W` | 按住 | 正向速度输入。普通模式下驱动前后方向速度；旋转模式下参与旋转状态中的线速度合成。 |
| `S` | 按住 | 反向速度输入。和 `W` 方向相反。 |
| `A` | 按住 | 左向输入，并触发/保持 `CHASSIS_AVOID` 侧向运动模式。 |
| `D` | 按住 | 右向输入，并触发/保持 `CHASSIS_AVOID` 侧向运动模式。 |
| `Shift` | 按下边沿 | 申请进入 `CHASSIS_ROTATE` 小陀螺模式；如果当前轮速已经低于阈值则立即切换，否则置位等待，轮速满足后再进入。 |
| `Shift` | 松开边沿 | 在 `CHASSIS_ROTATE` 中松开会退出小陀螺，回到普通站立控制，并短暂保持前向跟随。 |
| `C` | 按下边沿 | 记录 `C_WakeTime` 并蜂鸣提示。 |
| `C` | 松开边沿 | 腿长切回 `MID`。 |
| `C` | 按住 | 普通模式下将 `C` 斜坡输入作为前后速度来源；同时腿长先保持 `MID`，超过约 1200 ms 后切到 `FLY`。 |
| `Q` | 按住 | 在非 `SAFE`、未锁定时，腿长保持 `SHOOT_BUFF`。 |
| `E` | 松开边沿 | 在非 `SAFE`、未锁定时，腿长切回 `MID`。 |
| `R` | 按下边沿 | 在非 `SAFE`、未锁定时，触发 `CLIMB_ACT_STEP_20CM_SINGLE` 单段 20 cm 爬台动作；如果已经处于爬台准备阶段，则继续发送 `ROUTE_CLIMB_SIG`。 |
| `F` | 按下边沿 | 在未处于跳跃流程时，按任一路测距门限触发 `JUMP_ACT_STEP_5CM` 跳跃动作，并记录命中的 `distance_jump`。 |
| `G` | 按下边沿 | 触发双段爬台组合：`CLIMB_ACT_STEP_20CM_DOUBLE` 后接 `CLIMB_ACT_STEP_15CM`；如果已经在 20 cm 单段爬台准备阶段，则继续发送 `ROUTE_CLIMB_SIG`。 |
| `X` | 按下边沿 | 发送 `SWITCH_DIR_SIG`，切换底盘前后方向逻辑。 |
| `V` | 右拨杆上档保护时按住 | 连续约 60 个 decision 周期后调用一次 `RstGimbal_V()`，用于云台相关复位；右拨杆中档/下档无效。 |
| `Ctrl` | 单独按住 | 当前没有单独功能，只作为 `Ctrl + W` 组合键的一部分。 |
| `Z` | - | 已解析为键盘位，但当前控制逻辑未使用。 |
| `B` | - | 已解析为键盘位，但当前控制逻辑未使用。 |

## 组合按键

| 组合键 | 触发方式 | 功能 |
| --- | --- | --- |
| `W` 双击 | 第二次按下边沿，间隔小于约 300 ms | 进入加速/boost 逻辑，蜂鸣提示，`boost_flag` 置位；之后在无 `C/G` 时会把腿长压到 `LOW`，最长约 8 s 后回 `MID`。 |
| `Ctrl + W` | 同时按住超过约 300 ms | 触发 `JUMP_ACT_REVERSE_SLOPE` 反坡跳跃动作。触发前会检查任一路测距门限，当前配置要求 `distance` 或 `distance_uart10` 在该跳跃 profile 的 `distance_min_mm` 和 `distance_max_mm` 之间。 |
| `A + W` | 同时按住 | 进入侧向避障/横移模式，并请求前左 45 度斜向运动；速度按 `sqrt(2)` 放大，跟随角加入对应 45 度偏置。 |
| `D + W` | 同时按住 | 进入侧向避障/横移模式，并请求前右 45 度斜向运动。 |
| `A + S` | 同时按住 | 进入侧向避障/横移模式，并请求后左 45 度斜向运动。 |
| `D + S` | 同时按住 | 进入侧向避障/横移模式，并请求后右 45 度斜向运动。 |

## 模式相关行为

- `W/S` 没有 `A/D` 时，状态机会发送 `WS_pressed_SIG`。如果当前在 `CHASSIS_AVOID`，该事件会退出侧向模式回到 `CHASSIS_NORMAL`。
- `A/D` 按住时，状态机会发送 `AD_pressed_SIG`。普通站立状态收到后进入 `CHASSIS_AVOID`；在旋转模式和避障模式中该事件只保持当前模式。
- `CHASSIS_NORMAL` 下，`W/S` 主要决定前后速度；如果 `C` 按住，则优先用 `C` 的斜坡速度输入。
- `CHASSIS_AVOID` 下，`A/D` 决定横移速度；若同时有 `W/S`，会进入 45 度斜向运动逻辑。
- `CHASSIS_ROTATE` 下，`Shift` 控制进入/退出，小陀螺角速度目标由功率限制计算；键盘方向键只参与旋转模式中的线速度合成。
- 哨兵模式 `UnifiedMode_IsSentry()` 下，PC 模式的底盘平移和旋转目标主要来自导航 USB 数据；本地 `W/S/A/D` 不再直接给底盘速度，但 `Shift`、动作键等状态触发逻辑仍在右拨杆下档条件下执行。

## 鼠标输入

`state_machine_update()` 会读取鼠标 `x/y` 和左右键到 `StateMachine`。鼠标移动不直接参与底盘速度决策，但在右拨杆下档 PC 模式下，`BoardComm_InfoUpdate()` 会把 `mouse_x` 转成 `BoardCommSend.rc_receive_yaw`，把 `-mouse_y` 转成 `BoardCommSend.rc_receive_pitch`，并随 `PCKey`、`state_info` 一起通过 CAN 发给上板/云台侧。

## 未覆盖的遥控拨杆组合

本文件聚焦键盘输入。`task_decision_state.c` 中还存在遥控器拨杆/拨轮组合，例如右拨杆模式切换、左拨杆触发、`ch4` 触发上台阶/小陀螺、特殊摇杆组合切换兵种模式或云台 PC 模式；这些不属于键盘输入，未在按键表中展开。
