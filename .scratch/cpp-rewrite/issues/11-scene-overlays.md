# 11 — 在三维场景中展示巡逻轨迹与坡面补偿分配

**What to build:** 操作者在同一原生场景中看到世界罗盘、云台参考/实测指向、扫掠拖尾，以及重力投影、补偿合力与四轮补偿箭头。

**Blocked by:** 07 — 用真实底盘控制驶入坡台并验证坡度重力补偿；09 — 在原生三维窗口中驾驶、暂停、重置与切换模式

**Status:** ready-for-agent

- [x] 保留世界罗盘、大 Yaw 航向、小 Yaw 机械走廊、实际视轴、理想视轴和按相位着色的拖尾，T 可切换拖尾。
- [x] 箭头使用真实关节轴、偏置和世界/底盘坐标变换，转动相机或移动底盘后仍正确。
- [x] B 键及已有补偿参数控制真实模块的补偿开关；箭头明确表示补偿分量，面板/记录区分补偿需求与最终输出，开关后场景同步变化。
- [x] 共享场景绘制入口可由交互和离屏渲染复用，不再实现一套控制逻辑。
- [x] 原生场景/图像检查覆盖巡逻关键相位、坡面不同朝向与补偿开关，验证几何锚定和符号。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
