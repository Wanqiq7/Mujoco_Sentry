# 06 — 在巡逻和平移中持续执行定速与变速小陀螺

**What to build:** 操作者在巡逻或移动工况中启用定速/变速小陀螺，指定种子后可重复获得相同转速剖面，模式请求持续生效。

**Blocked by:** 04 — 使用 CAD 参数运行完整双 Yaw 与 Pitch 巡逻；05 — 让真实 Omni 在平地完成脚本移动与轮端限幅

**Status:** ready-for-agent

- [x] 通过共享模块的持续命令入口启用/退出小陀螺，不以一次性设置模式后被下一周期覆盖。
- [x] 保留定速档位、变速范围、最小跳变、驻留和半余弦过渡行为，几何相关上限由 CAD 参数推导。
- [x] 支持现有启动选项和显式随机种子；在共享模块增加必要的种子输入，实车默认随机策略保持不变。
- [x] CSV/诊断记录转速目标、实测、过渡状态；云台继续补偿底盘运动，平移与自转共享轮端限制。
- [x] 原生测试覆盖同种子可复现、方向、幅值/驻留/加速度约束，以及巡逻和平移并行时的闭环；相关固件模式回归通过。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
