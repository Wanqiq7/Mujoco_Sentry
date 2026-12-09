# 10 — 在折叠面板中观察六组实时遥测波形

**What to build:** 操作者在原生窗口中展开状态或波形面板，独立折叠并滚动六组曲线，实时比较目标、指令、实测和误差，同时保存兼容 CSV。

**Blocked by:** 09 — 在原生三维窗口中驾驶、暂停、重置与切换模式

**Status:** ready-for-agent

- [x] 左右面板默认折叠，H/G 或标题点击切换；展开后占独立区域，不覆盖三维场景。
- [x] 六组波形、默认展开组、滚动与过渡区间标记保持现有语义，窗口缩放后仍可用。
- [x] 状态显示移动目标速度、移动指令速度、实测平移速度、云台误差、滑移、倾角、补偿、功率及饱和状态。
- [x] 显示数据取自公开只读诊断接口/Topic，不绕过访问权限或在 UI 复制控制求解。
- [x] 真实窗口测试覆盖布局不重叠、点击/滚动/缩放、持续物理推进和 CSV 列兼容；必要遥测接口通过固件回归。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
