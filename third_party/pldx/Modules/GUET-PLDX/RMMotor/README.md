# RMMotor

## 1. 模块作用
RoboMaster 电机驱动模块。实现 CAN 收发、反馈解析和 Motor 接口。
Manifest 描述：RoboMaster电机驱动模块

## 2. 主要函数说明
1. Decode: 解析电机反馈数据帧。
2. SendData: 打包并发送控制数据。
3. TorqueControl / CurrentControl: 力矩和电流控制路径。
4. Update / GetFeedback / Control: 标准驱动接口。
5. GetCurrentMAX / GetLSB: 模型相关换算参数。

## GM6020 电流环

GM6020 使用电调内部电流环。电机 ID 1–4（反馈 `0x205–0x208`）
使用控制帧 `0x1FE`，ID 5–7（反馈 `0x209–0x20B`）使用 `0x2FE`。
每个电机占两字节，大端有符号电流指令，`±16384` 对应 `±3 A`；
电调固件需支持这两个电流控制帧。驱动不再发送 GM6020 的电压控制帧
`0x1FF/0x2FF`。

`MODE_CURRENT` 沿用归一化 `velocity` 字段（`[-1, 1]`），
`MODE_TORQUE` 沿用 N·m 输入，按减速比和 `0.741 N·m/A` 转为电流。
松开、失能及超过 75 °C 的输出均为零电流。
M3508/M2006 保留 `0x200/0x1FF` 电流控制帧；四个控制组独立拼包。

## 3. 接入步骤
1. 添加模块并配置 model、feedback_id、can_bus_name、reverse。
2. 上电先确认反馈在线，再开放控制输出。
3. 在上层通过 Motor* 调用该驱动。

标准命令流程：
    xrobot_add_mod RMMotor --instance-id rmmotor
    xrobot_gen_main
    cube-cmake --build /home/leo/Documents/bsp-dev-c/build/debug --

## 4. 配置示例（YAML）
module: RMMotor
entry_header: Modules/RMMotor/RMMotor.hpp
constructor_args:
  - param:
      model: RMMotor::Model::MOTOR_M3508
      reverse: false
      feedback_id: 0x201
      can_bus_name: can1
template_args:
[]

## 5. 依赖与硬件
Required Hardware:
  - can

Depends:
[]

## 6. 代码入口
Modules/RMMotor/RMMotor.hpp

## LibXR 2.0 静态装配

使用 xrobot 1.0.1 的 `module` / 有序 `args`；构造函数显式注入外设与服务，实例按依赖顺序创建。参数名和顺序以头文件中的构造函数为准，固件示例见 `User/RobotConfig/`。

保留 PLDX 控制、协议、超时与离线保护。 `OnMonitor()` 由生成的监控循环直接调用。
