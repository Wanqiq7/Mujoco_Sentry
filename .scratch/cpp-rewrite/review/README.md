# C++ 迁移工单拆分审阅

状态：proposed。用户已选择本地 Markdown、默认 triage 状态和 AGENTS.md；配置与工单正文等待整体拆分审阅通过后发布。当前草稿不是 ready-for-agent 工单，也未开始迁移实现。

本次审阅确认的是工单粒度、阻塞边及跟踪配置。不会据此自动执行迁移或删除 Python。

## 工单

| 编号 | 标题 | 直接阻塞 |
| --- | --- | --- |
| 01 | [冻结可复现的旧链路参考工况与参数来源](./01-reference-cases.md) | 无 |
| 02 | [用原生工具从随附 CAD 资源生成并加载模型](./02-native-cad-model.md) | 无 |
| 03 | [让真实 Gimbal 在仿真时钟下闭环控制一个关节](./03-real-gimbal-first-loop.md) | 无 |
| 04 | [使用 CAD 参数运行完整双 Yaw 与 Pitch 巡逻](./04-cad-gimbal-patrol.md) | 02, 03 |
| 05 | [让真实 Omni 在平地完成脚本移动与轮端限幅](./05-real-omni-translation.md) | 02, 03 |
| 06 | [在巡逻和平移中持续执行定速与变速小陀螺](./06-deterministic-rotor.md) | 04, 05 |
| 07 | [用真实底盘控制驶入坡台并验证坡度重力补偿](./07-slope-compensation.md) | 06 |
| 08 | [在完整控制会话中暂停、续跑和一致重置](./08-session-reset.md) | 06 |
| 09 | [在原生三维窗口中驾驶、暂停、重置与切换模式](./09-interactive-driving.md) | 08 |
| 10 | [在折叠面板中观察六组实时遥测波形](./10-telemetry-panels.md) | 09 |
| 11 | [在三维场景中展示巡逻轨迹与坡面补偿分配](./11-scene-overlays.md) | 07, 09 |
| 12 | [从原生仿真导出可复现截图与视频](./12-native-media-export.md) | 11 |
| 13 | [显式切换已验收快照与本地固件源码](./13-source-modes.md) | 03 |
| 14 | [完成原生全场景回归与实时性能验收](./14-native-acceptance.md) | 01, 10, 12, 13 |
| 15 | [交付可移动且运行资源完整的 Linux 安装目录](./15-relocatable-install.md) | 10, 12, 13 |
| 16 | [在双重验收通过后删除旧 Python 链路并完成交付](./16-remove-python.md) | 14, 15 |

每张草稿包含完整交付行为和勾选验收标准。发布位置为本地约定的 issues 目录，发布时状态改为 ready-for-agent。阻塞条件仍独立生效。

## 配置草稿

- [AGENTS.md 入口](./setup/AGENTS.md)
- [本地工单约定](./setup/issue-tracker.md)
- [默认状态名](./setup/triage-labels.md)
- [领域文档约定](./setup/domain.md)

发布时，入口位于工程根目录，三个配置文档位于 docs/agents。

## 审阅要点

- 粒度是否适合一张工单在一个新的上下文中完成；是否有需要合并/拆分的项。
- 仅保留真实门槛的阻塞边；01、02、03 当前无阻塞，表示可被选择，不代表必须并行执行。
- 14 与 15 分别验证功能/性能和可重定位交付；16 必须等待二者完成，才删除旧 Python 实现。
- 工单包含必要的固件默认行为回归，保留现有未提交修改。

