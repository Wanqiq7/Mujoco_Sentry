# Issue tracker: Local Markdown

本工程的工单和规格使用本地 Markdown；发布工单不调用外部跟踪器。

- 每项工作位于 `.scratch/<feature-slug>/`。
- 每张正式工单位于 `.scratch/<feature-slug>/issues/<NN>-<slug>.md`，从 01 按依赖顺序编号，一张工单一个文件。
- 工单记录 What to build、Blocked by、Status 和可勾选的验收标准；Blocked by 列出直接阻塞它的工单编号和标题。
- 默认状态为 `ready-for-agent`。状态词汇见 `triage-labels.md`；已有阻塞的 ready-for-agent 工单仍须等待所有阻塞完成后才能开工。
- 执行时优先选择所有阻塞均已完成的工单；ready-for-agent 不表示阻塞自动解除。
- 讨论追加在对应文件的 Comments 部分。完成证据记录在工单中；不得因为子工单完成而擅自修改或关闭父工单。
- 审阅草稿位于独立 review 目录，标记 proposed，不能当成已发布工单或已授权实现。
- 如任务涉及固件工程，代码修改遵守该工程的本地规则；本批工单仍在本工程统一跟踪。
