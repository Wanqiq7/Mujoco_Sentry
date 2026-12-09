# 14 — 完成原生全场景回归与实时性能验收

**What to build:** 维护者通过 C++/CTest 入口运行全部已迁移场景，得到行为覆盖、CAD 差异、可复现性、固件兼容性及性能的验收报告。

**Blocked by:** 01 — 冻结可复现的旧链路参考工况与参数来源；10 — 在折叠面板中观察六组实时遥测波形；12 — 从原生仿真导出可复现截图与视频；13 — 显式切换已验收快照与本地固件源码

**Status:** ready-for-agent

- [x] 原有规划/控制/动力学/接触/输入/窗口/输出场景均映射到原生测试或明确的人工观测证据，未执行或跳过不得算通过。
- [x] 坡面门槛维持 13°、10 s 净下移小于 4 cm、拟合漂移速度小于 4 mm/s，比较固定与变速小陀螺。
- [x] 同配置/种子/初态重复运行可复现，暂停、恢复、重置和显示倍率不改变控制时序；CAD 与 float 差异有单独对照。
- [x] 当前机器在 1440×900、1 倍速下验证至少 30 FPS，分别记录面板收起/展开场景与批量吞吐，结果可追溯。
- [x] 相关固件宿主回归、生成和构建实际通过，共享配置默认值保持实车原有行为。
- [x] 本工单只提供功能/性能通过证据；安装包迁移验证单独完成，两者都通过前保留旧 Python 链路。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
