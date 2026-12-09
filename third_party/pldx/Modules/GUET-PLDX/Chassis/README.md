# Chassis

MC02 单板 `sentry` 使用 `Chassis<Omni>`：四个驱动轮、一个完整 CMD 快照、底盘独立 IMU、裁判系统和功率限制在本地连接。Mecanum/Helm 实现继续随源码保存，正式产品使用 Omni。上游来源见 `UPSTREAM.md`。

## 控制与状态归属

Omni 的 1 ms 控制周期依次获取传感器、更新电机反馈、处理完整控制快照、计算运动目标、正逆运动学、动力学与功率限制，再下发电机命令。快照包含命令、实际来源、遥控/导航模式、在线状态、控制 revision 和折展请求。模式与命令在同一个锁内采用，避免来源切换时组合不同帧。

| 输入 Topic | 内容 |
| --- | --- |
| `control_state` | `CMD::ChassisControl`，包含完整控制快照 |
| `chassis_ref` | 裁判功率上限、缓冲能量等 |
| `chassis_euler` | 底盘独立 IMU 欧拉角，用于航向反馈 |
| `chassis_ahrs_quaternion` | ImuLink 已应用安装旋转的 q_WB，用于坡度补偿 |
| `chassis_gyro` | 底盘独立 IMU 角速度，rad/s |
| `yawmotor_angle` | 大 Yaw 相对底盘的关节角，rad |
| `configuration_feedback` | Gimbal 发布的折展位置、Yaw 角及原始电机反馈时间 |

遥控离线快照立即清除运动命令和对齐状态。快照超过 100 ms 时进入 RELAX；前馈超过 30 ms 时清零，运动命令仍按自身时效处理。使用控制快照的接收时间，不让重复控制周期刷新其寿命。`Chassis::GetEvent()` 为通用底盘保留事件入口；Omni 每个周期采用完整快照，瞬时模式设置会由下一周期覆盖。旧双板的 `ApplyControlCommand()` 入口已移除。

## 模式与折展

`Omni.hpp` 内的 `Pldx::ChassisControl` 定义稳定模式值：RELAX=0、INDEPENDENT=1、ROTOR=2、FOLLOW=3、NAVIGATION=4、ROTOR_VARIABLE=5、NAVIGATION_ROTOR=6、HOLE=7。完整快照路径接受遥控 RELAX/FOLLOW/ROTOR，或 AI NAVIGATION/NAVIGATION_ROTOR；遥控释放优先。`ROTOR_VARIABLE` 为独立同向非周期变速小陀螺模式（当前未接入遥控/导航快照流程），通过 `VariableRotorProfile` 按随机目标转速、随机驻留与半余弦平滑过渡生成角速度参考，复用 `ROTOR` 的构型联锁、平移解算、平移/功率动态缩放与 `ChassisMotionMode::ROTOR` 上报。

遥控折叠先令底盘进入 HOLE，按 +45° 对齐；误差不超过 0.05 rad，且实际反馈时间连续满 50 ms 后允许 BOTTOM。展开先保持 HOLE，满足同样对齐条件后允许 TOP；到 TOP 后按 FOLLOW 回零，满 50 ms 才可进入请求的小陀螺。重复读取同一传感器帧不会积累额外时间；模式未实际进入、样本时间倒退或间隔超过 50 ms 会重建对齐区间。反馈无效时输出 RELAX/HOLD，控制来源 revision 变化和遥控掉线会复位协调状态。

手动 HOLE 平移沿既有 45° 车头映射，控制量与速度单位转换在底盘完成。Gimbal 执行本地 `configuration_fold_command`，并发布实际反馈；该模块不直接控制折叠电机。

## 测量反馈

每 4 ms 发布固件内部的 `chassis_motion_state`，提供偏航角速度、陀螺仪有效性、反馈在线状态和旋转模式。轮速正解与轮在线状态保留在本地测量状态中，不再生成或发布导航 `chassis_feedback` 数据包。

同时保留 `chassis_motion_state`、`chassis_imu_yaw`、`chassis_imu_yaw_valid`、`chassis_capacitor_capacity`、`chassis_capacitor_valid` 和历史名称 `dualboard_chassis_mode`。IMU 有效性按原始 Topic 接收时间计算；读取缓存不刷新时间。无有效电容信息时容量为 255。坡度补偿收到首个有效四元数后启用，拒绝非有限值或范数退化的四元数，并归一化输入。底盘 IMU 断流后继续使用最近收到的四元数，沿用既有保持行为；航向反馈有效位独立到期。

## 几何、动力与构造

`Chassis::Param` 包含 `chassis_param`、16 组 PID、线程优先级和 Topic 名；`task_stack_depth` 为独立构造参数。Omni 的四个 `motor_steer_*` 参数填 `nullptr`。完整有序配置见主工程 `User/RobotConfig/sentry.yaml`，与 C++ 结构体字段顺序一致。

| 参数 | 单位 / 作用 |
| --- | --- |
| wheel_radius / wheel_to_center | m，轮半径和轮心距 |
| reduction_ratio | 电机到输出轴减速比 |
| mass_kg / yaw_inertia_kg_m2 | kg / kg·m²，动力学分配 |
| max_acceleration_mps2 / max_angular_acceleration_rad_s2 | 推导导航前馈限幅 |
| rotor_speed_scale | 平移时保留的自旋转速比例 |
| wheel_resistance / error_compensation | 轮侧阻力矩及补偿斜坡轮速；0 关闭 |
| ff_max_force_n / ff_max_torque_nm | 0 自动推导、正数指定、负数关闭对应前馈 |
| variable_rotor_* | `ROTOR_VARIABLE` 转速上下限（rad/s）、最小跳变（rad/s）、峰值角加速度（rad/s²）、驻留区间（s）与方向符号 |

普通导航采用车体系物理速度 m/s、rad/s；导航小陀螺使用导航给定的有符号 wz，并按轮速上限、平移和功率状态缩放。速度 PID、轮速 PID、坡度和阻力补偿持续工作，RELAX 释放电机。

坡度补偿使用 `chassis_quaternion_topic_name` 指定的四元数，默认 `chassis_ahrs_quaternion`。坐标系遵循 [工程坐标系约定](../../../GLOSSARY.md#坐标系与单位)。ImuLink 的 `rotation` 是传感器到车体系的安装旋转，发布的 `q_WB = q_WS * rotation.conjugate()` 已将其去除，底盘不再次施加安装旋转。取 `up_body = q_WB.conjugate() * (0,0,1)`，抗重力平面合力为 `mass_kg*9.81*up_body.xy`，以零附加偏航力矩分配到四轮。REP 103 的前向、左向补偿力在轮力合成处转换为现有分配通道的 `(-F_left, F_forward)`，保持补偿的实际受力方向与姿态一致。复合倾斜由完整旋转计算。

近水平的平滑启用使用平面投影模长：`u = clamp(norm(up_body.xy)/sin(PI/50), 0, 1)`、`gain = u*u*(3-2*u)`，同一个增益同时乘 X、Y 分量。零倾角输出为零，达到约 3.6° 后恢复完整重力投影；在同一坡面转动车体不会因分轴启用而改变补偿方向或大小。质量和功率限制沿用当前配置，实机须标定 ImuLink 的安装旋转并核对补偿方向。

## 依赖恢复与验证

可编辑源码是主工程 `tools/vendor/Chassis/`，运行 `python3 tools/package_dm_imu.py --module Chassis` 生成确定性 Git bundle，更新 `Modules/modules.yaml` 后由 XRobot 更新锁并恢复 `Modules/GUET-PLDX/Chassis/`。只修改忽略的检出不能形成可交付版本。

在主工程运行 `bash tools/Linux/test_single_board.sh` 和 `bash tools/Linux/build.sh --skip-format`。测试使用真实控制模块与 LibXR，替换电机硬件及操作系统时钟/调度边界。CAN 压力、任务栈水位和整车标定另见主工程 `docs/single-board-bringup.md`。
