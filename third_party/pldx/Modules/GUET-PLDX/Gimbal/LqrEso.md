# LqrEso 单头文件组件

`#include "LqrEso.hpp"` 即可使用，只依赖 C++17 标准库和目标平台的数学运行库。控制器无需链接额外 C/C++ 实现、LibXR、RTOS 或电机驱动。`LqrEso` 是单轴核心，`PitchLqrEso` 在同一头文件中增加上游的可选 Pitch 适配。每轴使用独立实例。

本组件保持 LYHrmer/gimbal-lqr-eso 固定提交 `d056b38b1ba081f670e4613a33d6e598510e2b24` 的数学表达式、判断顺序和状态推进。MIT 版权和许可随头文件保存。内部函数改为命名空间中的 `inline`，状态声明顺序适配 Ozone；内部类型不承诺与上游 C 的二进制布局兼容。

## 参数与一次调用

`Param`、`Reference`、`Feedback` 是简单数据结构，使用 `{}` 初始化并明确填写参数。零初始化参数不能运行，先调用 `Validate()` 或检查 `GetState().initialized`。构造或 `Configure()` 执行校验并清除历史；`Reset()` 只清除运行历史和故障，不替换配置。

```cpp
LqrEso axis(validated_param);
LqrEso::Reference reference{};
reference.position_rad = target_angle;
reference.velocity_rad_s = target_velocity;
reference.acceleration_rad_s2 = target_acceleration;
reference.age_s = reference_age;
reference.valid = reference_is_valid;
LqrEso::Feedback feedback{};
feedback.position_rad = measured_angle;
feedback.velocity_rad_s = measured_velocity;
feedback.age_s = feedback_age;
feedback.valid = feedback_is_valid;
const auto output = axis.Calculate(reference, feedback, measured_dt);
```

`output.status` 为 `LqrEso::Status::OK` 时，`output.torque_nm` 是最终受限力矩。首次有效调用返回 `WARMUP`，输出零；故障返回具体原因并锁存、清历史、输出零，后续正常数据不会自行恢复。调用方负责实际停机，并在处理故障后显式复位。暖机零力矩不等于能保持重力负载。

`Output` 同时提供 `unconstrained_torque_nm`、`feedforward_nm`、`feedback_nm`、`integral_nm`、`compensation_nm`、`disturbance_nm`、位置/速度误差和 `flags`。标志使用 `LqrEso::Flag::TORQUE_LIMITED` 等位枚举。`GetState()`、`GetParam()` 返回只读引用，方便观察 ESO、积分和历史；所有访问与计算由调用方串行化，不支持跨线程直接并发读写。

参数包括 J/B、已求得的 `k_position/k_velocity`、可选积分与库仑摩擦、ESO 带宽和补偿系数、各项限幅与斜率，以及时序和运行边界。`eso_gain=0` 保留观测、关闭补偿；`eso_bandwidth_rad_s=0` 关闭观测并要求补偿系数也为零。`SetTorqueLimit()` 可更新最终限额，硬限幅优先于斜率连续性。

## 坐标、时间和已知负载

- 角度使用连续展开的 rad，速度 rad/s，加速度 rad/s²，力矩 N·m，时间 s。核心不自动做最短角差，也不生成轨迹或转换 IMU 坐标。
- 反馈和参考须方向一致、属于同一控制坐标；传入实际 dt 和源数据年龄。完整三维运动学及大/小 Yaw 耦合仍属于调用方。
- 默认 ESO 使用上一拍最终受限命令。只有确有前一完整控制区间平均执行力矩时，才填写 `applied_torque_nm` 并设置 `applied_torque_valid=true`；即时电流和 CAN 提交记录不能冒充该量。
- `CalculateWithLoad(reference, feedback, dt, current_load, previous_load)` 传入已知被动力矩，模型为 `J*a = motor_torque - drag - load + residual`。调用方明确提供当前和前一区间负载，切勿在最终输出后另加同一负载。

## Pitch

`PitchLqrEso::Param` 的 `control` 是上述单轴参数，其余字段为 `pitch_enabled`、内置重力系数及关节范围。开启 Pitch 时，每次 `Calculate(reference, feedback, pose, dt)` 提供 `Pose` 的关节角/速度、重力倾角、年龄和有效位。控制角、关节角、重力倾角含义独立。

内置保持力矩为 `gravity_cos_nm*cos(theta_g) + gravity_sin_nm*sin(theta_g)`。已有自定义重力曲线时，两个内置系数设为零，调用 `CalculateWithGravity(..., current_holding_torque_nm)`。适配器保存上一周期的重力历史，供 ESO 使用；当前保持力矩进入总限幅和积分抗饱和。故障与暖机输出的重力分量为零。

该适配采用上游平面关系 `joint_ref = joint + world_ref - world_feedback`，不能替代任意倾斜轴的三维变换。`ReferenceBounds()` 返回向内舍入后的同一组 float 边界，外部限位应复用它。输出 `control` 包含核心结果，另有 `gravity_feedforward_nm` 和 `joint_reference_rad`。

## 离线整定与验证

宿主工程 `tools/gimbal_lqr_eso/tune_lqr.py` 原样保留上游离散 ZOH/DARE 工具，详细命令见该目录 README。工具只生成候选增益和线性极点，Q/R、ESO 带宽及补偿限制仍需独立选择与验证，不自动更新产品配置。可编译示例为 `tools/gimbal_lqr_eso/example.cpp`，其中全部数值是合成演示值。

宿主工程 `tools/tests/lqr_eso` 保存带哈希的原始 C 参考，仅用于对照测试。生产头文件与该目录无链接依赖。完整软件验证记录见宿主 `docs/gimbal-lqr-eso-validation.md`。

当前 `Gimbal.hpp` 未使用此组件；现有小 Yaw 滑模、Pitch 串级 PID、辨识持位与电机控制路径按已有配置运行。
