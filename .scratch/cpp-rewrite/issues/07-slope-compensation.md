# 07 — 用真实底盘控制驶入坡台并验证坡度重力补偿

**What to build:** 操作者运行原生坡面工况，从出生点驶入坡台、停驶并自转，可开关坡度重力补偿，比较补偿需求、最终输出和下坡漂移。

**Blocked by:** 06 — 在巡逻和平移中持续执行定速与变速小陀螺

**Status:** ready-for-agent

- [x] 有限宽度缓坡、主坡和平台的视觉参数与解析接触面一致；保留逐轮跨接缝及驶离边缘行为。
- [x] 补偿来自仿真实际底盘姿态和 CAD 物理参数，经真实共享模块求解；补偿需求与限幅后的最终轮端输出分开记录。
- [x] 原生接触测试覆盖根部子树质心参考、随机姿态/速度、接触算术一致性及时间步收敛。
- [x] 支持坡角、转速、时长、种子和接触步长诊断；CSV 覆盖位置、倾角、补偿开关、平滑增益及四轮分配。
- [x] 13°、10 s 定速及变速小陀螺工况净下移均小于 4 cm、拟合漂移速度均小于 4 mm/s；还验证从原出生点实际驶入坡台。
- [x] CAD 纠正后失败须定位并报告，不静默放宽门槛；共享模块补偿/开关改动通过相关固件回归。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
