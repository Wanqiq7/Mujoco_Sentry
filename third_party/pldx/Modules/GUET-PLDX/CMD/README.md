# CMD

控制命令中枢，保存遥控输入和 HostData 汇总的完整 AI 命令，调用 `FeedRC()` 或 `FeedAI()` 后同步仲裁和发布。

ET08A 的 `Data::remote.mode` 携带 SD 的底盘遥控／AUTONAV 选择，`gimbal_mode` 携带 SC 的 COMMON／自瞄选择，另携带 RELAX/FOLLOW/ROTOR 和折叠请求。AI 快照的 `chassis_motion` 携带导航 NAVIGATION/NAVIGATION_ROTOR，默认 NAVIGATION。两路按各自有效状态采用 AI 或回退遥控。`GetCtrlMode()` 表示底盘选择；`GetGimbalCtrlMode()` 表示云台选择；`GetControlSelection()` 原子读取底盘模式、实际底盘来源和 revision。模式或底盘来源变化时更新 revision，供既有折展流程核对交接。`FeedAI()` 整体替换 AI 槽，不合并分片。

- 活动遥控源在线则保留，另一在线源有操作时接管；失联时寻找在线源。支持 ET08A 和裁判链路 Referee；默认输入为 ET08A。
- 手动及 AI 底盘离线回退时，清零力前馈并撤销 ff_valid。导航和视觉各自离线时独立回退遥控数据。
- 遥控 RELAX 清零底盘命令，优先于在线导航；全部遥控离线清零全部输出、禁止开火，先更新 Online() 再触发失控事件。
- 自瞄发射要求视觉在线、AI 开火建议与遥控许可同时成立。手动发射使用遥控请求，最终动作由发射机构决定。
- 手动云台为归一化输入，AI 云台为 rad、rad/s、rad/s²；导航速度为 m/s、rad/s，力前馈为 N、N、N·m。

构造参数依次为 mode、chassis_cmd_topic_name、gimbal_cmd_topic_name、launcher_cmd_topic_name、control_state_topic_name。默认 Topic：

| Topic | 类型 | 用途 |
| --- | --- | --- |
| chassis_cmd | ChassisCMD | 底盘运动与力前馈 |
| gimbal_cmd | GimbalCMD | 云台参考 |
| launcher_cmd | LauncherCMD | 开火许可 |
| control_state | ChassisControl | 同次仲裁的底盘命令、实际来源（`source`）、两路原始运动请求（`remote_motion`、`navigation_motion`）、遥控在线、revision 与折叠请求 |

各输入线程直接调用 Feed 接口；CMD 使用互斥锁串行化写入、仲裁和 Topic 发布。在线状态、视觉在线状态及底盘卸力请求通过原子值提供给控制任务。同步事件与 Topic 回调中可以读取状态，不得递归调用 Feed 或 SetCtrlMode；回调不得持锁回写 CMD。

ET08A 在 UART 线程解析输入，先调用 `FeedRC()`，再通过 EventBinder 发送拨杆模式事件。`GimbalCMD.control_mode` 与 `ai_online` 描述同帧命令的解释方式，不触发模式切换；Gimbal 的 `SetMode()` 管理事件进入动作。底盘实际来源由 CMD 仲裁，本地 Chassis<Omni> 根据该来源选择原始运动请求并执行折展联锁。

主机集成测试位于 BSP 的 tools/tests/et08a 和 tools/tests/gimbal_autoaim，覆盖独立模式选择和逐路回退、发射许可、失控恢复与真实控制输出。
