# 15 — 交付可移动且运行资源完整的 Linux 安装目录

**What to build:** 使用者将安装目录复制到新位置后，可直接交互驾驶、运行无窗口批量、重建模型、执行诊断和导出媒体，无需原 CAD、固件运行目录或 Python 环境。

**Blocked by:** 10 — 在折叠面板中观察六组实时遥测波形；12 — 从原生仿真导出可复现截图与视频；13 — 显式切换已验收快照与本地固件源码

**Status:** ready-for-agent

- [x] CMake 安装收纳程序、模型生成/诊断工具、独立配置、URDF/MJCF/两种网格、所需非系统运行库、媒体工具及许可证。
- [x] 程序和资源通过安装相对位置定位，动态库/工具查找可重定位，不残留开发机绝对路径。
- [x] 在不同目录且隔离原 CAD、固件运行目录和 Python 环境后，实际验证交互、无 DISPLAY 批量、模型重建、诊断、截图与视频。
- [x] 固定快照模式支持干净源码构建/CTest/安装而不运行 Python；对运行库依赖进行审计，宿主系统图形驱动边界有说明。
- [x] 交付使用文档与可追溯清单；不要求用户通过旧 Python 启动脚本或全局虚拟环境运行。
- [x] 安装验证失败不得触发旧链路删除；本工单可与功能/性能综合验收并行，但结果分别记录。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
