# 02 — 用原生工具从随附 CAD 资源生成并加载模型

**What to build:** 操作者不访问原 CAD 目录，也能用 C++ 工具生成简化或完整网格模型，并在原生 MuJoCo 检查入口中加载展开姿态。

**Blocked by:** None — can start immediately

**Status:** ready-for-agent

- [x] 工程收纳所需 URDF、简化及原始网格和来源/许可证说明，资源路径可重定位。
- [x] 模型生成保留质量、质心、完整惯量、关节轴与原点、展开姿态、联动约束、执行器及传感器定义。
- [x] 生成的坡台视觉几何与解析地形共享同一份参数定义，保持有限宽度分段平面和原有边界约定。
- [x] 原生生成与加载入口覆盖模型目录、输出模型、强制重建和完整网格选项；缺失资源给出可操作的错误。
- [x] CTest 验证模型能被独立 MuJoCo C SDK 加载、关键物理量/命名/约束正确；构建和运行均不调用 Python。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
