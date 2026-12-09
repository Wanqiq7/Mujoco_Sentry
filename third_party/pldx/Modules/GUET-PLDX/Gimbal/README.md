# Gimbal

小 Yaw 和 Pitch 直接跟踪世界姿态目标，使用云台 IMU 姿态和角速度闭环。两个 Yaw 轴保留各自的 `YawSmc`，Pitch 使用 LibXR 双环 PID。

## 控制链

`gimbal_euler` 提供姿态反馈，`gimbal_gyro` 的 Z/Y 分量分别提供小 Yaw/Pitch 角速度反馈。关节角采用 `joint = encoder - zero`，用于发布相对角度、Pitch 限位和大 Yaw 跟随。小 Yaw 不做软件角度限位。`syaw_zero`、`pit_zero` 和 `yaw_zero` 分别是小 Yaw、Pitch 和大 Yaw 的编码器零点。

## 电机角色

- `motor_syaw`：由独立 SMC 跟踪世界 Yaw 目标。
- `motor_pit`：由双环 PID 跟踪世界 Pitch 目标。
- `motor_yaw`：大 Yaw 执行器，COMMON 与普通自瞄由独立 SMC 使用本轴 IMU 航向和陀螺仪航向角速度反馈。COMMON 按小 Yaw 编码器偏角实时跟随；普通自瞄保持世界航向，超过独立门限后回中。跟随／回中的位置参考为当前本轴 IMU 航向加小 Yaw 完整相对偏角，额外速度、加速度参考为零，由陀螺仪反馈提供阻尼。`yaw_follow_deadband_rad` 保留为普通自瞄回中完成容差及大小符原有跟随死区，COMMON 不用它裁减偏角。普通自瞄视觉失效立即转手动跟随；大小符保留编码器路径，巡逻保留世界系轨迹。
- `motor_fold` 通过编码器角度和电机角速度闭环。主控使用单独配置的滑模参数解算力矩。导航 `TOP` 对应展开位 `π/2 rad`，`BOTTOM` 对应折叠位 `0 rad`。

折叠轴从当前编码器角平滑移向请求端点，到位后继续闭环保持。`lifter_current_pos` 由编码器角和端点容差判定，`transform_state` 从展开位的 `0` 增至折叠位的 `100`。折叠轴的初始参考速度 `2 rad/s` 和到位容差 `0.1 rad` 取自 `foldable_gimbal`。惯量 `0.001 kg·m²`、力矩上限 `1 N·m` 及滑模增益为台架试调初值。联调前，在达妙上位机将折叠电机的 `PMAX` 设为 `2π rad`（约 `6.283185 rad`）并保存，与固件 `DM4310_PMAX` 的反馈解码量程一致。

手动摇杆输入继续按控制周期积分成世界姿态目标。AI 命令的 Yaw/Pitch 作为绝对角输入。两路 `YawSmc` 按 QDU TSMC 解算当前周期的力矩并做单级对称限幅。系统辨识采用原始 IMU 角速度；编码器角单独参与一致性诊断和限位，`YAW_ONLY` 对应小 Yaw。

## 三阶段辨识

同目录新增的 `LqrEso.hpp` 提供独立、仅需标准 C++17 的 LQR-ESO 组件，包含
`LqrEso` 与可选 Pitch 适配 `PitchLqrEso`。它尚未接入本模块的运行控制路径。
参数、状态、时序契约及示例见 [LqrEso.md](LqrEso.md)。

`SystemIdentify.hpp` 接入 `third_party/prbs_isid` 的完整 PRBS 激励、非参数频响和积分最小二乘流程，来源固定为 LYHrmer/gimbal-lqr-eso 的 `d056b38b1ba081f670e4613a33d6e598510e2b24`，保留 MIT 许可。C 算法、频点、原始角速度和六类质量判定保持上游实现；本机适配生命周期、单位、机械限位与电机下发口径。

构造时将现有 `LibXR::RamFS*` 作为 `param` 后的可选参数传入，即注册 `gimbal_id` 命令。`gimbal_id start yaw|pitch|both` 显式启动，`abort` 中止，`status` 查询状态，`result` 输出完整报告。上电不自动运行；完成或中止进入 RELAX 并保留结果，下一次成功启动才清空。`both` 按小 Yaw→Pitch 运行，质量未通过仍继续另一轴，保护触发则中止整轮。

操作者必须固定底盘、大 Yaw 及展开的折叠机构，先核对小轴方向、零位、行程和闭环持位，再启动。辨识锁住进入时的世界参考，小 Yaw 用现有 SMC，Pitch 用现有串级 PID 与重力补偿；只向当前轴叠加 PRBS。辨识期间不注入大 Yaw 运动扰动补偿。默认 40 ms PRBS 时钟、508 拍激励约 20.32 s，初始幅值上限小 Yaw 0.5 N·m、Pitch 0.2 N·m。

辨识输入是传给 `Motor::Control` 的限幅后 N·m 命令，包含保持力矩和激励。使能、清错与释放不计入力矩样本；下一控制周期用对应响应与上一提交命令更新。该输入不证明 CAN 发送成功，也不代表实际轴力矩。驱动标度、额外限幅、量化和温度保护需在实机核对。Pitch 的 `known_torque_nm` 只参与激励幅值预算，不从拟合输入扣除；`pit_lc`/`pit_theta` 继续沿用已有配置。

报告保留来源、运行编号、配置、参考姿态、每轴结果、失败原因及 PRBS/频响/相干度/陀螺一致性诊断。`valid` 只表示通过上游门限；参数须经人工复核后更新控制配置。整车操作与实机验收步骤见宿主工程 `docs/gimbal-identification.md`。

大、小 Yaw 从零力矩起步或反向时可在当拍达到幅值上限。周期延迟超过 20 ms 时仍按当前参考和反馈解算。非有限输入可能产生非有限力矩，由电机接口接收。

`ThreadFunc()` 每周期依次调用 `Update()`、`ParseCMD()` 和 `Control()`。`Update()` 刷新并发布反馈，`ParseCMD()` 更新控制目标。常规模式下，`Control()` 限制 Pitch 目标并解算力矩，再按各电机的反馈状态选择使能、清错或下发力矩。Pitch 解算得到非有限力矩时，仅该轴使用零力矩。`SetMode()` 集中处理模式进入动作。

## 参数契约

XRobot 按 `Gimbal::Param` 和 `ControlParam` 的声明顺序展开映射。产品配置和非对称回中门限的生成回归位于整车工程的 `tools/tests/gimbal_autoaim/test_config.py`。一个 `ControlParam` 的字段顺序为：

```yaml
pid_pit_angle: {k: 1.0, p: 2.0, i: 0.0, d: 0.0, i_limit: 0.0, out_limit: 8.0, cycle: false}
pid_pit_omega: {k: 1.0, p: 0.4, i: 0.0, d: 0.0, i_limit: 0.0, out_limit: 2.0, cycle: false}
yaw_smc: {c: 20.0, k: 120.0, epsilon: 0.5, q: 21.0, p: 27.0, error_deadband_rad: 0.0, ftsmc_switch_rad: 0.0174532925, sat_boundary: 1.0, ftsmc_enable: true}
syaw_smc: {c: 20.0, k: 120.0, epsilon: 0.5, q: 21.0, p: 27.0, error_deadband_rad: 0.0, ftsmc_switch_rad: 0.0174532925, sat_boundary: 1.0, ftsmc_enable: true}
fold_smc: {c: 20.0, k: 120.0, epsilon: 0.5, q: 21.0, p: 27.0, error_deadband_rad: 0.0, ftsmc_switch_rad: 0.0174532925, sat_boundary: 1.0, ftsmc_enable: true}
```

`manual` 和 `auto_aim` 各自包含 Pitch 双环 PID、`yaw_smc` 和 `syaw_smc`。大、小 Yaw 的对称力矩幅值上限分别为 `yaw_torque_limit_nm` 和 `syaw_torque_limit_nm`（N·m），转动惯量分别为 `j_yaw` 和 `j_syaw`。省略 `syaw_torque_limit_nm` 时，两轴沿用 `yaw_torque_limit_nm`。

折叠轴在各模式统一读取 `manual.fold_smc`。XRobot 要求 `auto_aim.fold_smc` 也出现在配置中，该字段填 `YawSmc::Param{}`。`Param` 直接配置折叠轴端点 `fold_bottom_rad`、`fold_top_rad`，到位容差 `fold_tolerance_rad`，参考速度 `fold_ramp_rad_s`，惯量 `j_fold` 和力矩上限 `fold_torque_limit_nm`。

小 Yaw 机械边界 `small_yaw_min_rad`、`small_yaw_max_rad` 与普通自瞄回中门限 `auto_aim_recenter_trigger_min_rad`、`auto_aim_recenter_trigger_max_rad` 都是 `Param` 的直接成员，均为相对 `syaw_zero` 的角度。回中完成复用 `yaw_follow_deadband_rad`。

巡逻 Pitch 使用围绕世界系零角的圆角三角波。`patrol.pitch_amplitude_rad` 是单侧摆幅（rad），`patrol.pitch_period_s` 是完整往复周期（s），`patrol.pitch_turn_fraction` 是两个端点换向段合计占周期的比例（无量纲）。圆角比例默认 `0.2`，沿用原先 20% 换向、80% 匀速的轨迹；有效范围为 `0 < pitch_turn_fraction <= 1`，`1` 表示无匀速段，非有限值或越界值使巡逻进入事件被忽略。每个端点的换向时间为 `pitch_turn_fraction * pitch_period_s / 2`。固定摆幅和周期时，增大该比例会降低换向加速度并提高中段匀速速度。整车 YAML 将该字段放在 `pitch_period_s` 后、IMU 主题名之前，重新生成并构建固件后生效。

## 检查

```sh
# 在整车工程根目录运行
cmake -S tools/tests/gimbal_autoaim -B build/tests/gimbal_autoaim -G Ninja
cmake --build build/tests/gimbal_autoaim
ctest --test-dir build/tests/gimbal_autoaim --output-on-failure -R 'identify|prbs_upstream|tsmc'
```

## 大 Yaw 关节反馈（`nav_yaw_joint`）

`Gimbal::YawJointFeedback` 在 `Gimbal.hpp` 中定义 8 字节小端负载 `{float angle_rad, float velocity_rad_s}`。`Update()` 筛选并发布样本，经导航 USB 链路由 `navigation_tx` 发送。

- 两个字段来自同一帧电机 CAN 反馈：`angle_rad = abs_angle - yaw_zero`，`velocity_rad_s = omega`。电机 `reverse` 已在解码时同时作用于二者；DM 电机 `omega` 为 rad/s，未做额外传动比换算。正方向与现有 `yawmotor_angle` 相同。
- 采样时间不放在负载内，而是写入 LibXR 包头的 48 位微秒时间戳，取值为该帧 CAN 接收时刻（MCU `Timebase` 微秒，截断到 48 位）。不是发布或打包时刻。
- 仅在电机在线、无错误、数值有限且序号更新时发布，同一帧不会重复发送。
- 实机零位 `yaw_zero` 仍是占位值，零位、方向与安装标定由工单 Wanqiq7/Pldx_ws#11 验证。

测试：整车工程 `tools/tests/gimbal_autoaim` 的 `yaw_joint_feedback` 用例，从真实 `Gimbal::Update()` 到 Topic 回调检查采样、时间戳和负载字节。

产品 SC 上／中档选择 COMMON，下档独立选择普通 AUTO_AIM；SD 只选择底盘遥控／AUTONAV。基本模式由 EventBinder 的 SC 事件进入，CMD 上下线事件进入 RELAX；首帧命令提交后重放当前 SC 档位。`GimbalCMD.control_mode` 与 `ai_online` 只描述同帧输入。模式回调和控制周期复用同一互斥锁与 LibXR 最新快照；命令先于事件到达时暂时保持目标，不放松电机或清除折叠保持。巡逻、buff、`VISION_IDLE` 与辨识继续使用事件入口。视觉失效时普通 AUTO_AIM 回退遥控，摇杆 yaw 方向与 OP 一致。折展命令由本地 Chassis<Omni> 根据实际底盘来源协调，Gimbal 执行折叠轴控制；来源切换沿用 control_revision 重置折展参考。
