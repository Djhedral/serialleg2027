# 底盘任务层开发说明

本文档面向后续维护 `Custom/Tasks` 的开发者，说明当前任务层的文件结构、职责边界和修改规范。

## 1. 目标与边界

- 本层负责底盘手写任务逻辑，不负责修改 `qm_FSM` 生成代码。
- 当前重构目标是“保行为整理”，不是“改控制策略”。
- 控制链路、估计链路、决策链路已经按职责拆分，新增功能时应优先落到对应模块，不要再把逻辑堆回单个大文件。

## 2. 目录结构

### 头文件

- `Inc/task_control.h`
  - 控制任务对外公开接口。
  - 现在只暴露 `task_control(void *)`。
- `Inc/task_control_internal.h`
  - 控制任务私有头文件。
  - 主要给 `task_control*.c` 使用，当前也被 `task_decision_internal.h` 间接引用。
  - 定义 `control_runtime_t`、控制链路内部函数声明，以及兼容旧变量名的宏映射。
  - 其中一部分控制侧共享符号，例如 `system_d`、`new_modle`、`pSuperCap`，目前会被决策侧使用。
- `Inc/task_decision.h`
  - 决策任务对外公开接口。
  - 除任务入口外，还保留给生成 FSM 和其他模块使用的桥接接口。
- `Inc/task_decision_internal.h`
  - 决策任务私有头文件。
  - 只给 `task_decision*.c` 使用。
  - 定义 `decision_runtime_t`、内部 helper 声明，以及兼容旧变量名的宏映射。
- `Inc/task_estimate.h`
  - 估计任务对外公开接口。
  - 现在只暴露 `task_estimate(void *)` 和 `imu_update(void)`。
- `Inc/task_general.h`
  - 任务层共享基础依赖。
  - 这次重构没有把它继续做全仓库 include 清理，后续修改时不要顺手扩大它的职责。
- `Inc/task_receive.h`
  - 接收任务头文件。
  - 本轮没有重构。

### 源文件

- `Src/task_control.c`
  - 控制任务薄入口。
  - 只负责初始化和 4ms 循环调度。
  - 固定顺序为：`system_estimate -> system_update -> system_output`。
- `Src/task_control_core.c`
  - 控制核心计算。
  - 负责 `controller_initialize`、`motor_initialize`、`system_estimate`、`system_update` 及其内部 helper。
- `Src/task_control_output.c`
  - 控制输出与收口逻辑。
  - 负责 `system_output`、电机关断、功率限幅、CAN 复位、输出辅助函数。
- `Src/task_decision.c`
  - 决策任务薄入口。
  - 负责等待通知、驱动状态机 tick、串联决策链路。
- `Src/task_decision_state.c`
  - 状态机初始化和更新。
  - 负责 RC/拨杆到 QP 事件的映射。
- `Src/task_decision_input.c`
  - 输入处理。
  - 负责 `Class1_handler`、速度目标、跟随目标、boost、输入滤波和 ramp。
- `Src/task_decision_support.c`
  - 决策侧支撑逻辑。
  - 负责板间通信打包、腿长切换、公用 helper，以及给生成 FSM 调用的桥接符号。
- `Src/task_estimate.c`
  - 估计链路单文件实现。
  - 当前仍保持单文件，但内部已经按“任务入口 / IMU 更新 / 状态更新 / vWheel Kalman”分段整理。
- `Src/task_receive.c`
  - 接收任务。
  - 维持原状，除非编译收口需要，不要顺手重构。

## 3. 当前职责分层

### 控制链路

- `task_control.c` 只保留调度，不放业务细节。
- `task_control_core.c` 只做“算什么”。
- `task_control_output.c` 只做“怎么发出去”和“输出前的保护”。
- 控制侧临时状态已经收拢到 `control_runtime_t`。
- 以下全局符号为了兼容外部模块保留在控制侧，不要随意改名或改成 `static`：
  - `system_d`
  - `new_modle`
  - `WheelMotor`
  - `HipMotor`
  - `pSuperCap`
  - 以及已经被其他文件 `extern` 的兼容对象

### 决策链路

- `task_decision.c` 只保留任务循环和主串联顺序。
- `task_decision_state.c` 只放状态机相关逻辑。
- `task_decision_input.c` 只放遥控器/键鼠输入解释和目标生成。
- `task_decision_support.c` 只放桥接函数、共享状态和板间通信。
- 决策侧临时状态已经收拢到 `decision_runtime_t`。

### 估计链路

- `task_estimate.c` 目前不拆文件。
- 如果只是增加内部估计 helper，应优先使用 `static` 函数并放回该文件对应分段。
- 如果将来确实要继续拆分，前提是不会破坏 `imu_update()` 的外部接入方式。

## 4. 对外接口规则

### 可以公开的内容

- `task_control.h` 只暴露控制任务入口。
- `task_estimate.h` 只暴露估计任务入口和 `imu_update()`。
- `task_decision.h` 可以暴露任务入口和必须给外部/FSM 使用的桥接接口。

### 不应公开的内容

- 控制和决策内部 helper、内部运行时结构、兼容旧变量名的宏映射，不应放到公开头文件。
- 新增的模块内共享声明，优先放到 `task_control_internal.h` 或 `task_decision_internal.h`。
- 如果声明已经同时被 control 和 decision 使用，但又不希望继续扩大 `task_control_internal.h` 的职责，后续应考虑再抽一层任务层共享私有头，而不是继续堆进公开头文件。
- 不要让仓库其他目录直接 include 私有头文件；私有头的使用范围应尽量限制在 `Custom/Tasks/Src`。

## 5. 修改代码时的落点规则

新增或修改逻辑时，按下面的落点处理：

- 改控制回路初始化、状态估计、LQR/PID 更新：
  - 放到 `task_control_core.c`
- 改输出、电机使能、功率限制、CAN 清理：
  - 放到 `task_control_output.c`
- 改状态机初始化、事件投递、拨杆状态切换：
  - 放到 `task_decision_state.c`
- 改遥控器、键鼠、跟随、boost、输入滤波、速度目标：
  - 放到 `task_decision_input.c`
- 改板间通信、腿长切换、公用桥接接口：
  - 放到 `task_decision_support.c`
- 改 IMU 更新、估计状态、轮速 Kalman：
  - 放到 `task_estimate.c`
- 改生成状态机行为：
  - 不要直接改 `qm_FSM/directory1/*.c`
  - 应修改状态机模型后重新生成

## 6. 编码规范

### 文件职责

- 薄入口文件只保留任务循环、初始化顺序、调度顺序。
- 计算逻辑和输出逻辑分开，不要混写。
- 一个文件只承担一个主职责，避免再次出现“大杂烩文件”。

### 符号可见性

- 能 `static` 的函数就 `static`。
- 新增状态优先收进运行时结构体，不要继续散落成新的文件级全局变量。
- 只有在外部模块必须访问时，才保留全局符号。

### 接口兼容

- 以下接口名已经被外部模块或生成 FSM 依赖，修改前必须先确认影响面：
  - `RC_Lost_handler`
  - `follow_descision`
  - `NormalOrPC`
  - `SetLegLength`
  - `GetLegLength`
  - `up_adjust_start`
  - `up_adjust_end`
  - `imu_update`

### 调度顺序

- `task_control()` 中 `system_estimate -> system_update -> system_output` 的顺序不能改。
- 功率限制、CAN 复位、关输出逻辑不能提前或延后到改变行为的时机。
- `task_decision()` 中通知、tick、状态更新、输入处理、板间通信的顺序也不要随意改。

### 生成代码

- 不直接手改 `qm_FSM` 生成文件。
- 如果发现生成代码里有不理想写法，先在说明里记录风险，再决定是否修改模型。

## 7. 工程文件同步要求

新增 `Custom/Tasks/Src` 源文件后，必须同时同步：

- `MDK-ARM/h723.uvprojx`
- `MDK-ARM/h723.cproject.yml`

否则 VS Code 构建和 Keil 构建会出现文件集不一致。

## 8. 最小验证要求

修改任务层后，至少执行一次工程构建：

```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\build-keil.ps1
```

涉及行为改动时，建议额外回归：

- 正常模式切换
- 旋转模式切换
- 避障/跟随相关切换
- RC 丢失处理
- 腿长切换限制
- 板间 CAN 信息发送
- 跌倒关输出与恢复路径

## 9. 不建议的做法

- 不要把新逻辑直接塞回 `task_control.c` 或 `task_decision.c`。
- 不要把模块内私有函数声明塞进公开头文件。
- 不要修改 `qm_FSM` 生成文件来做临时修补。
- 不要在没有外部依赖需求的情况下新增全局变量。
- 不要只改 `.uvprojx` 或只改 `.cproject.yml` 其中一个工程文件。

## 10. 维护建议

- 每次新增功能，先判断它属于“控制 core / 控制 output / 决策 state / 决策 input / 决策 support / 估计”中的哪一层。
- 如果一个修改同时跨越多个职责，优先拆成多处小改动，不要为了图省事重新耦合模块。
- 如果发现某个文件开始重新变大，优先检查是否职责边界被破坏，而不是继续往里堆代码。
