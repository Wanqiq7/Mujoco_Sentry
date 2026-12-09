# 16 — 在双重验收通过后删除旧 Python 链路并完成交付

**What to build:** 维护者在功能/性能验收和安装目录迁移验证均通过后，彻底移除本工程旧 Python 实现，让纯 C++ 工程与可移动安装目录成为唯一交付。

**Blocked by:** 14 — 完成原生全场景回归与实时性能验收；15 — 交付可移动且运行资源完整的 Linux 安装目录

**Status:** ready-for-agent

- [x] 先核对功能/性能综合验收与安装迁移验证的实际通过证据，任一未完成时不得删除旧实现。
- [x] 删除本工程旧 Python 实现、测试、诊断入口、字节码/缓存和旧启动引用，不在工程内另留归档副本。
- [x] 保留非 Python 验收数据、参数/源码来源、设计文档与 C++ 实现；不删除全局 Python 环境、固件工具或其他工程。
- [x] 清理后再次执行干净 CMake 构建、CTest、安装和移动后的交互/批量/模型生成/诊断/媒体冒烟验证，证明没有隐藏 Python 依赖。
- [x] 更新默认启动与构建文档，交付安装目录、完整 C++ 源码、依赖来源/许可证及验收报告。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
