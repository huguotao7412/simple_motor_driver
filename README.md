# 无刷电机控制实验室

**新会话从 [项目进度与交接](docs/项目进度.md) 开始。** 这里记录最近一次实机结果、当前接线、标定值和下一步任务。

[第六、七阶段电压模式 FOC 与速度 PI](docs/电压模式FOC.md) 已扩展到[10～200 rpm M/T 混合测速版](build/foc_10_to_200rpm_mt_12v_f407zg.hex)。最新实机反馈 10、15 rpm 两档仍有顿戳，25 rpm 以上档位顺滑，低速扰动正在定位。[Kp=0.09 对照版](build/foc_continuous_kp009_12v_f407zg.hex) 的旧版三档[正向](build/kp009_20261224_203715.svg)与[反向](build/kp009_reverse_20261224_203950.svg)数据仍作为基线。

默认运行[第三阶段三相 PWM 验证](docs/SVPWM验证.md)。只接探索者 F407ZG 和串口，PC6～PC8 输出逻辑 PWM，PC9 保持低电平，驱动板断开。

切回 [AS5600 与 VOFA+ 手转测试](docs/AS5600与VOFA调试.md) 时，将 Core/User/App/app.h 的 MOTOR_EXPERIMENT 改成 EXP_HAND_TURN 再编译，或下载保留的第二阶段 HEX。

- [硬件清单](docs/硬件清单.md) · [伺服与旋钮实验](docs/FOC%20深度实验与力反馈旋钮方案.md)
- [固件架构与开发顺序](docs/架构.md) · [手写代码](simple_motor_driver/Core/User/) · [应用入口](simple_motor_driver/Core/User/App/app.c)
- [自研驱动板](hardware/README.md) · [编译检查](tests/build_smoke.py)

## 工程使用

从 STM32CubeIDE 导入内层 `simple_motor_driver/` 工程。已有工程刷新后重新构建，确认编译日志包含 User/App/app.c 和 User/Targets/explorer_mini/board.c。CubeMX 继续打开原来的 .ioc。保留用户代码选项，重新生成后检查 main.c 的 Includes、2、3 三处 USER CODE，以及 Debug、Release 的 Core 源目录。

安装 Python 3 并将 ARM GCC 加入 PATH 后，在仓库根目录运行 `python tests/build_smoke.py`。也可用 `--cc "完整的 arm-none-eabi-gcc.exe 路径"` 指定编译器。脚本独立编译并链接两种配置，临时 ELF 自动清理，不操作开发板。它不验证 IDE 工程导入或实机时序。
