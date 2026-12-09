# 01 — 冻结可复现的旧链路参考工况与参数来源

**What to build:** 在迁移期间仍可运行旧仿真，按固定工况产出可由 C++ 验收程序读取的参考数据、参数来源与误差判据，让后续实现能逐项解释与旧行为的差异。

**Blocked by:** None — can start immediately

**Status:** ready-for-agent

- [x] 覆盖平地巡逻、平移、定速/变速小陀螺、坡面漂移、控制开关与输入边界，记录各工况配置、种子、初始状态和预期结果。
- [x] 记录实际模型、控制源码与依赖版本及内容哈希，包含固件工作区未提交修改；不重置或覆盖已有修改。
- [x] 区分 CAD 刚体惯量、附加 armature、控制器 CAD 等效惯量，以及历史固件名义惯量，列出允许出现数值差异的原因。
- [x] 参考结果使用无需 Python 即可读取的数据格式；将历史 PASS 与本次实际执行结果区分，未执行的项目不得记为通过。
- [x] 明确原有命令行选项、CSV 列及快捷键的兼容清单，为删除旧链路提供覆盖证据。


## Completion evidence

Implemented in the native C++ chain. See [acceptance report](../../../validation/acceptance.md), `validation/native-tests.log`, `validation/gui-test.log`, `validation/relocated-desktop-benchmark.log` and the firmware package/build logs. Firmware host runs report 116/119 passes; the same three failures reproduce on the baseline and are documented as pre-existing exceptions, not passes. The final clean rebuild and post-deletion smoke run passed; post-review results are in `validation/review-tests.log`.
