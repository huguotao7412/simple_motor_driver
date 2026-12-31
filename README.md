# STM32F407 单电机 FOC 实验

目前做了手转读角、三相 PWM 观察、电角度标定和分档调速等基础实验。STM32F407 读取 AS5600，速度 PI 输出 q 轴电压指令，经 SimpleFOC Mini 驱动 2804 电机。驱动板没有相电流采样。位置伺服和电流闭环还在计划中。

**实验进度**　[历史实测与接线记录](docs/项目进度.md)中，10、15 rpm 两档平均速度接近目标，但转动仍有顿挫。25 rpm 及以上手感较顺，25 rpm 的对照数据尚未采集完整。下一步先在同一版固件下对比这三档。

**源码版本**　[九档电压模式 FOC](docs/电压模式FOC.md) 在 `3642a29` 中使用角度差分和 15 ms 一阶低通。早期 M/T 版的实测结果单独保留。仓库包含多个 HEX，I0=8 无法区分具体版本。

**待实机验证**　[平滑速度环与力反馈旋钮](docs/平滑速度环与旋钮.md) 已写好源码并通过电脑端模拟，尚未用 ARM GCC 编译和上电测试。

默认运行[第三阶段三相 PWM 验证](docs/SVPWM验证.md)。只接探索者 F407ZG 和串口，PC6～PC8 输出逻辑 PWM，PC9 保持低电平，驱动板断开。

切回 [AS5600 与 VOFA+ 手转测试](docs/AS5600与VOFA调试.md) 时，将 Core/User/App/app.h 的 MOTOR_EXPERIMENT 改成 EXP_HAND_TURN 再编译，或下载保留的第二阶段 HEX。

- [硬件清单](docs/硬件清单.md) · [伺服与旋钮实验](docs/FOC%20深度实验与力反馈旋钮方案.md)
- [固件架构与开发顺序](docs/架构.md) · [手写代码](simple_motor_driver/Core/User/) · [应用入口](simple_motor_driver/Core/User/App/app.c)
- [自研驱动板](hardware/README.md) · [编译检查](tests/build_smoke.py)

## 工程使用

从 STM32CubeIDE 导入内层 `simple_motor_driver/` 工程。已有工程刷新后重新构建，确认编译日志包含 User/App/app.c 和 User/Targets/explorer_mini/board.c。CubeMX 继续打开原来的 .ioc。保留用户代码选项，重新生成后检查 main.c 的 Includes、2、3 三处 USER CODE，以及 Debug、Release 的 Core 源目录。

安装 Python 3 并将 ARM GCC 加入 PATH 后，在仓库根目录运行 `python3 tests/build_smoke.py`（默认 PWM 验证）或 `python3 tests/build_smoke.py --foc 150rpm`（九档速度环，最高目标 200 rpm）。也可用 `--cc "完整的 arm-none-eabi-gcc.exe 路径"` 指定编译器。电脑端回归测试只需本机 GCC，运行 `python3 tests/run_host.py`。脚本独立编译并链接两种配置，临时 ELF 自动清理，不操作开发板。它不验证 IDE 工程导入或实机时序。
