# 05 — 让真实 Omni 在平地完成脚本移动与轮端限幅

**What to build:** 操作者在无窗口模式选择现有移动剖面，真实 Omni 通过四轮驱动完整 CAD 模型平移，并获得指令、实测、滑移和饱和遥测。

**Blocked by:** 02 — 用原生工具从随附 CAD 资源生成并加载模型；03 — 让真实 Gimbal 在仿真时钟下闭环控制一个关节

**Status:** ready-for-agent

- [x] 实例化真实 Chassis<Omni>、CMD 和必要 PowerControl，经公开命令/反馈边界运行，完成轮序、符号、减速比、角速度/RPM 与力矩换算验证。
- [x] 迁移平地解析四点接触，使用正确的接触点速度参考，每个最大 0.1 ms 物理子步刷新接触力，控制保持 1 kHz。
- [x] CAD 质量、轮几何和控制器物理参数统一配置；阶跃、方形、圆形和正弦移动剖面及速度/加减速覆盖选项可用。
- [x] 默认通过共享模块显式配置关闭总功率裁剪，同时保持既有轮端力矩/轮速/降额行为；可开启真实功率限制并观察其生效。
- [x] 保留移动 CSV 列和功率、速度误差、四轮滑移及饱和标记；数值批量模式不初始化窗口。
- [x] 原生测试覆盖运动学往返、力矩映射、接触一致性和移动闭环，相关固件默认功率与输出路径回归通过。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
