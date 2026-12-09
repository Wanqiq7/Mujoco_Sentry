# 12 — 从原生仿真导出可复现截图与视频

**What to build:** 操作者以现有媒体参数在不打开交互窗口的情况下导出 PNG 和 MP4，画面包含同一套相机及三维叠加，并可同步导出 CSV。

**Blocked by:** 11 — 在三维场景中展示巡逻轨迹与坡面补偿分配

**Status:** ready-for-agent

- [x] 保留截图目录、视频路径、相机、时长和帧率参数；简化/完整模型及动力学/理想回放均支持。
- [x] 离屏渲染与数值批量模式分离，纯数值运行无 DISPLAY 也不初始化显示；离屏图形后端可诊断。
- [x] 复用相同控制/接触推进与场景叠加，按仿真时间取帧，不因输出帧率改变控制时间步。
- [x] 通过原生工具或受控 ffmpeg 输出媒体，无 Python；校验图像/视频有效、尺寸/帧数/时长正确。
- [x] 输出失败有明确错误、资源清理和退出状态，媒体与 CSV 使用同一运行来源记录。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
