# 04 — 使用 CAD 参数运行完整双 Yaw 与 Pitch 巡逻

**What to build:** 操作者通过原生命令行启动真实 Gimbal 驱动的双 Yaw/Pitch 巡逻，切换已有云台开关或理想参考回放，并在 CSV 中比较参考和实测。

**Blocked by:** 02 — 用原生工具从随附 CAD 资源生成并加载模型；03 — 让真实 Gimbal 在仿真时钟下闭环控制一个关节

**Status:** ready-for-agent

- [x] 加载随附模型和独立仿真配置；云台物理及控制器物理参数来自 CAD，控制增益、周期与执行器限制保留既有数值。
- [x] 真实模块完成世界系等速双 Yaw 巡逻、Pitch 圆角三角波、重力补偿和展开机构保持，验证参考初始化与重新进入行为。
- [x] 共享模块以显式配置保留巡逻耦合前馈、Pitch 差分加速度裁剪和机械限位开关；固件默认值保持原行为。
- [x] 动力学与理想参考回放均可运行；对应命令行选项和云台 CSV 列保持兼容，诊断通过公开只读接口获取。
- [x] CTest 覆盖规划不变量、Pitch 关键相位、力矩/限位与坐标转换；输出 CAD 参数纠正和 float 算术造成的差异。
- [x] 本工单涉及的固件权威源、模块交付及相关宿主回归/固件生成构建一起验证，不只修改生成检出。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
