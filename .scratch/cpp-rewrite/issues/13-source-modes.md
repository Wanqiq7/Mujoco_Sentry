# 13 — 显式切换已验收快照与本地固件源码

**What to build:** 开发者能在固定控制模块快照与本地固件源码之间显式切换构建同一仿真，并从运行结果核对实际使用的控制源码。

**Blocked by:** 03 — 让真实 Gimbal 在仿真时钟下闭环控制一个关节

**Status:** ready-for-agent

- [x] 默认构建使用完整、可追溯的控制模块及依赖快照，开发模式通过显式设置使用本地权威源，避免混用不同来源的同名头文件。
- [x] 记录真实文件哈希、版本、配置和未提交修改；修改本地控制代码会在重建后反映到运行来源与模块行为。
- [x] 快照更新为显式原生流程，校验内容/来源/许可证；仿真中不独立维护控制补丁副本。
- [x] 快照与开发两种模式的从源码构建都不调用 Python/XRobot 生成器，缺失依赖给出可操作错误。
- [x] 以真实模块闭环测试比较两模式，快照与固件权威源及其正式交付内容可核对；保留用户既有修改。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
