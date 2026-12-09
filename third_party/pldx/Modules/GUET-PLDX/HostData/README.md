# HostData

HostData 是常驻的上位机业务调度模块，持有 TalosLink 与 NavLink。HostData 汇总完整 AI 命令，通过唯一 `CMD::FeedAI()` 即时提交；CMD 按 SD 底盘选择和 SC 云台选择独立仲裁，并允许两路分别回退遥控。Talos `following` 表示 SC 选择自瞄，与 SD 和视觉有效性无关。

- `HostData.hpp`：Topic 输入、命令寿命、原有导航行为请求、CMD 提交与业务反馈组装。被接受的 `behavior_data` 把 `use_gyro_mode` 写入 AI 快照的 `chassis_motion` 并立即提交，首帧前为 NAVIGATION。
- `TalosLink.hpp`：视觉线协议和完整目标/开火建议 Topic；无命令超时检查。
- `NavLink.hpp`：导航线协议类型，复用 SharedTopic/SharedTopicClient；不处理 CMD。

构造参数依次为 CMD、导航 UART、视觉 UART、RamFS、角速度/欧拉角/发射/裁判 Topic 名、线程栈、优先级以及可选 Pitch/Yaw 关节 Topic 名。上层须在构造前创建 `nav_yaw_joint` 原始生产 Topic。HostData 先准备状态、业务回调及反馈订阅，最后装配接收端。

保留两路 CDC、13 字节 `vx_mps/vy_mps/wz_rad_s/valid` 导航控制和 Talos 报文。零速度为停车，`valid=false` 撤销导航输入；导航达到150ms、视觉超过150ms才撤销各自输入。有效新帧直接恢复资格；两路新输入和超时撤销使用同一 LibXR 互斥锁串行处理，整帧快照的状态更新与 CMD 提交保持顺序，状态锁在调用 CMD 前释放。

OP 期间仍更新缓存并执行原有超时；切 AUTO 采用仍有效的最新缓存，失效后下一有效帧直接恢复。

视觉按原1ms循环尝试反馈，能力帧距上次成功发送至少100ms。导航由原 Topic 更新触发发送，完整 Yaw 反馈保留生产时间戳和负载。外发六项为 team_info、game_info、online_info、offline_info、radar_info、nav_yaw_joint；radar_info 无主动生产，nav_gimbal_feedback 仅在固件内发布。

验证：独立 CMake 使用 `-DLIBXR_SOURCE_DIR=<path>` 运行 Talos 协议测试；`tests/run_velocity_contract_test.sh` 检查导航载荷、提交给 CMD 的速度与来源、无效输入及 150 ms 超时；本地底盘模式和电机输出由整车回归覆盖。完整模拟双 CDC→真实 CMD→回传验证位于 MC02 工程 `tools/tests/gimbal_autoaim`，裁判链路位于 `tools/tests/referee`。实机验收单独记录。
