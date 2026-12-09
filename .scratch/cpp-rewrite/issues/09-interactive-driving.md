# 09 — 在原生三维窗口中驾驶、暂停、重置与切换模式

**What to build:** 操作者打开原生窗口，以原有 WASD、Q、O、X、F、M、C、L 等操作驾驶和切换模式，并使用现有相机、暂停/倍速和重置功能。坡度补偿的 B 键展示在坡面三维叠加工单中完成。

**Blocked by:** 08 — 在完整控制会话中暂停、续跑和一致重置

**Status:** ready-for-agent

- [x] GLFW/MuJoCo/OpenGL 窗口显示完整机器人和坡台，保留窗口最小尺寸、相机预设/跟随、拖动旋转平移与缩放。
- [x] 按住移动采用现有世界系映射，斜向归一化、反向抵消；松手撤销目标请求，按既定减速度物理制动。
- [x] 失焦、暂停和重置后仍按住的方向键须释放再按；输入测试通过真实窗口事件验证。
- [x] 所有已有模式与开关键经公开命令接口触发；R 调用完整会话重置，保留窗口与配置。
- [x] 窗口关闭、显示倍率切换和持续运行测试通过，正常退出保存 CSV；窗口操作不改变 1 kHz 控制与接触子步时序。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
