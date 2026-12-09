# 08 — 在完整控制会话中暂停、续跑和一致重置

**What to build:** 操作者在批量控制会话中暂停、续跑或重置后，云台、底盘与随机剖面共同回到一致状态，重复运行与全新启动等价。

**Blocked by:** 06 — 在巡逻和平移中持续执行定速与变速小陀螺

**Status:** ready-for-agent

- [x] 共享模块提供必要的公开会话重置能力，覆盖 PID、巡逻相位、模式、功率历史、随机序列、模拟故障、命令和反馈缓存。
- [x] 物理状态、仿真时钟和控制状态在固定周期边界统一切换；不销毁仍在运行的模块线程，不泄漏重复订阅者。
- [x] 暂停期间仿真控制时钟停止，恢复不触发人为反馈超时；显示倍率/批量执行速度不改变轨迹。
- [x] 重置回到展开姿态并保留当前配置，输入抑制状态可以由窗口层使用；关闭会话能够有界退出并保存结果。
- [x] 原生测试比较连续多次重置与全新会话，验证无历史力矩/故障/随机状态残留及关闭存活性；实车默认复位/故障路径回归通过。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
