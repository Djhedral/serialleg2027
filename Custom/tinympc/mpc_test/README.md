# mpc_test · TinyMPC 的 PC 端独立调试包

把 TinyMPC 从固件工程里“借”出来，在 PC 上单独编译、运行、出图。

**纯新增目录，固件构建与烧录流程不受任何影响**：现有源码（`admm.cpp`、`types.hpp`、`tiny_wrapper.cpp`、`tiny_main.cpp` …）内容一行未改。

---

## 快速开始

1. 修改 `generated/tiny_data_workspace_pc.cpp` 中的参数阵（Q / R / Adyn / Bdyn / 边界等）；
2. 在 `mpc_test` 目录下执行：

   ```bat
   .\go.bat
   ```

3. 结果输出到 `output/bin/`：可执行文件、运行日志与曲线图。

> ⚠️ `go.bat` 检测到可执行文件已存在时会跳过重建。改过源码或参数阵后，请先删除 `output/bin/tiny_test.exe`，否则跑的还是旧程序。

## 目录结构

| 路径 | 说明 |
| --- | --- |
| `CMakeLists.txt` | CMake 构建脚本 |
| `go.bat` | 一键构建 + 运行 |
| `tiny_test.cpp` | PC 端测试主程序（闭环仿真、出图） |
| `generated/tiny_data_workspace_pc.cpp` | 生成的 workspace 参数阵 |
| `tools/codegen.py` | cache / workspace 参数生成脚本 |
| `port/` | PC 侧移植层（DWT 计时等） |
| `output/bin/` | 可执行文件、日志与曲线图 |
| `build/` | 中间产物 |

## 当前测试

- 对象：**一维线性跟踪**（1 维状态、1 维输入）
- 模型：`x⁺ = Adyn · x + Bdyn · u`
- 待调项：状态/输入维数与跟踪步数需要到源文件中修改（`types.hpp`、`tiny_test.cpp`、`tools/codegen.py`）
- 观察量：状态 `x` 与参考 `target`、控制量 `u`、ADMM 迭代次数 `iter`

## 目前结果

### L = 1, R = 1：出力较少，跟踪不明显

![L = 1, R = 1](output\bin\major.png)

### L = 2, R = 0.5：出力较多，跟踪明显

![L = 2, R = 0.5](output\bin\minor.png)

## 已知问题

- `codegen.py` 生成的内容还有小 bug（待补充细节）。

## 说明

- 上述图片需与本 README 放在同一目录才能正常显示；
- 固件端对应源码仍在 `Custom/tinympc/`，本目录仅用于 PC 侧算法验证，与烧录流程互不影响。
