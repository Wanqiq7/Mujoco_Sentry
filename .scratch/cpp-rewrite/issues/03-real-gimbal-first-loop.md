# 03 — 让真实 Gimbal 在仿真时钟下闭环控制一个关节

**What to build:** 通过一个最小无窗口工况，真实 Gimbal 从 MuJoCo 反馈求解并下发关节力矩；操作者能查看控制轨迹，并重复得到相同结果。这张工单建立后续共用的最小原生运行骨架。

**Blocked by:** None — can start immediately

**Status:** ready-for-agent

- [x] CMake 和显式 C++ 装配编译真实 Gimbal、CMD 及所需 LibXR 依赖，使用可追溯的初始源码快照；仿真构建/运行不依赖 Python 或 XRobot 生成器。
- [x] 通过公开 Motor 接口与 IMU Topic 输入真实反馈、接收使能/卸力/力矩命令；验证方向、零位、时间戳、序号和单位，不在适配层实现第二套控制律。
- [x] 反馈和控制按 1 kHz 仿真时间推进，物理输出每周期保持十个 0.1 ms 子步；暂停/加速执行不改变控制器所见时间间隔。
- [x] 调度固定参与任务的阶段顺序，持续保存线程局部状态；不依赖系统唤醒竞争，不反复重进任务入口冒充续跑。
- [x] 提供无 DISPLAY 可执行的闭环示例、最小轨迹输出和重复运行测试；必要固件/框架接入改动通过对应宿主回归，保护固件默认行为。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
