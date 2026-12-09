# DmImu

`DmImu` 是 DM-IMU-L1 六轴惯性测量单元的 LibXR / XRobot **经典 CAN** 模块，依据用户说明书 V1.4（2026-11-19，适用设备固件 2.1.0.0）附录 C、F 实现。接口沿用 ImuLink 的安装旋转和四类测量 Topic，并增加温度、分流超时检测与 CAN 诊断。

The module decodes DM-IMU-L1 classic CAN telemetry and publishes ImuLink-compatible LibXR payload types and units. CAN callbacks enqueue frames with local receive timestamps; the XRobot monitor task decodes and publishes them.

## 构造与运行

```cpp
DmImu(LibXR::CAN& can, const DmImu::Param& param = /* 默认配置 */);
```

- 默认从机请求 ID `0x001`、主机接收 ID `0x011`，均为 11 位标准数据帧，DLC 必须为 8。
- 设备出厂 CAN 主动上报关闭。默认 `poll_period_ms=10`，每轮请求加速度、角速度和选定姿态，约 100 Hz；设备通信类型需配置为 CAN。读取命令直接返回数据帧，无额外成功 ACK。
- `poll_period_ms=0` 只接收数据，适合已通过配套软件配置好主动上报的设备。主动输出位图至少开启加速度（bit3）、角速度（bit2）、所选姿态（Euler bit1 / quaternion bit0），并开启 CAN 上报。上报周期范围 1–1000 ms。
- `OnMonitor()` 调用 `Update()`；手动构造时由所属任务定期调用 `Update()`。接收槽池容量为 16，每次 Update 最多处理 16 帧，溢出丢弃新帧并计数。1 kHz 三项上报时建议 monitor 周期 1 ms，并关注丢帧计数。
- CAN 波特率与硬件滤波由 BSP 负责；本模块不会修改共享 CAN 端口配置。设备默认 1 Mbit/s。
- 所有 getter、`Update()`、寄存器读写都应在同一所属任务调用。实例须在 CAN 订阅期间始终存活，符合 XRobot 静态实例生命周期。

## 输出 Topic

| 参数 / 默认名称 | LibXR payload 类型 | 单位与行为 |
| --- | --- | --- |
| `gyro_topic_name` / `dm_gyro` | `Eigen::Matrix<float, 3, 1>` | rad/s，安装旋转后的 XYZ |
| `accl_topic_name` / `dm_accl` | `Eigen::Matrix<float, 3, 1>` | g，以 9.80665 m/s² 换算，兼容 ImuLink / BMI088 |
| `quaternion_topic_name` / `dm_quaternion` | `LibXR::Quaternion<float>` | 归一化、安装补偿后的 WXYZ |
| `euler_topic_name` / `dm_euler` | `LibXR::EulerAngle<float>` | 弧度，ZYX，从同一次发布的四元数导出 |
| `temperature_topic_name` / `dm_temperature` | `float` | ℃，来自加速度帧中的温度整数字节 |

加速度、角速度、姿态分别到帧分别发布，不会用一帧刷新其他测量的时间戳。CAN 协议没有设备采样时间或同步时间，因此不生成 ATOM `time_sync` Topic，也不宣称跨帧同一时刻采样。Topic 时间戳为 CAN 回调时的 MCU 接收时间，延迟处理不会使旧数据变新。

`rotation` 表示应用坐标系相对传感器坐标系的安装旋转：向量按 `v_app = rotation * v_sensor` 变换。姿态沿用 ImuLink 的 world-from-sensor 约定，按 `q_world_app = q_world_sensor * rotation.conjugate()` 补偿安装旋转。说明书未显式定义四元数左右变换方向，实际安装仍需用已知轴向动作核对。

## 姿态来源与协议细节

默认 `attitude_source=DmImu::AttitudeSource::EULER`：解码 CAN 中 **pitch、yaw、roll** 三个 uint16，分别映射 ±90°、±180°、±180°，重排为 LibXR roll、pitch、yaw 并按 ZYX 生成四元数。其余两路解码范围为加速度 ±235.2 m/s²、角速度 ±34.88 rad/s，不随用户设置的传感器量程索引改变 CAN 的映射常量。

`DmImu::AttitudeSource::QUATERNION` 使用 DATA[1..7] 中连续的四个 14 位 WXYZ 字段，按高位在前提取，再以 `raw / 16383 * 2 - 1` 还原并归一化。说明书给出了字段宽度和顺序，未逐位展开；实现参考[达妙公开 CAN 示例](https://github.com/dmBots/DM-IMU/blob/master/examples/mc02-can-transmit-receive-example/DM-IMU/dm_imu.c)中 X/Y/Z 的连续字段布局，W 读取 DATA[2] 的高 6 位（`>> 2`）。公开旧示例的 W 掩码 `0xF8` 会漏掉该字段最低位，本实现按连续 14 位契约使用全部高 6 位。选择此来源前请抓取设备帧与已知姿态比对；默认 Euler 路径避免依赖此未展开的位布局。

姿态来源固定选择一种，避免同时收到 Euler、quaternion 时重复发布或混合精度。四元数平方范数不在 [0.25, 2.25] 内视为无效，拒绝近零或明显异常数据。

## 在线与诊断

`IsOnline()` 只有在加速度、角速度和选定姿态三路均收到有效帧，且每路最后一次接收未超过 `online_timeout_ms`（默认 100 ms）时返回 true。ACK、另一种姿态来源及错误 ID / 类型 / DLC 的帧均不能延长在线状态。`GetOutput()` 返回最近测量值；使用者应结合在线状态和 Topic 时间戳判断是否可用。

- `GetDroppedFrames()`：ISR 接收槽池写入失败次数。
- `GetTxFailures()`：本地 CAN 驱动拒绝发送的次数；轮询下次 monitor 从失败项继续。
- `ReadRegister(cmd)` / `WriteRegister(cmd, uint32_t value)`：封装 `CC CMD OP DD DATA[4]`，四字节数值为小端。float 配置值需先复制其 IEEE754 位表示到 uint32_t。
- 返回 `OK` 仅说明本地 CAN 驱动接受了发送。设备应答通过 `GetLastResponse()` 和 `GetResponseCount()` 获取：包含 `command`、`ack`、`value`；ack 0 成功、1 命令不存在、2 数据无效、3 操作失败。主机应一次发一条配置命令，匹配编号并确认成功后再发下一条，超时 / 重试由调用方处理。

配置顺序遵循说明书：写 `0x20=1` 进入设置模式，逐项写入并读回，写 `0xFE=0` 保存，写 `0x20=0` 返回正常模式。地址 / 速率修改保存重启后生效，需要重新构造相应 ID 的模块及配置 BSP 波特率。模块不会自动校准、保存或重启设备；V1.4 已不支持旧 CAN 0x06–0x08 校准入口，校准使用 USB 配套软件。

## XRobot 配置示例

本 BSP 的可编辑源码位于 `tools/vendor/DmImu`。`tools/package_dm_imu.py` 将其打包为可重复生成的 `tools/vendor/DmImu.bundle` Git 源；`Modules/local-index.yaml` 指向该 bundle，原生 `xrobot setup --frozen` 在 `Modules/GUET-PLDX/DmImu` 恢复锁定检出。不要直接修改该检出；修改源码后执行 `python3 tools/package_dm_imu.py`，将输出的提交号更新到 `Modules/modules.yaml`，再运行 `xrobot setup`。`python3 tools/package_dm_imu.py --check` 核对源码、bundle 与锁文件一致性。

单板 `sentry` 产品使用本模块测量大 Yaw：CAN3、1 Mbit/s，请求 ID `0x70`，应答/数据 ID `0x71`，与 Pitch、小 Yaw 和折叠电机共用网段。设备加速度、角速度、Euler 分别以 **500 Hz（2 ms）** 主动上报，固件 `poll_period_ms=0`，保留 `base_gyro` 和 `big_yaw_*` 测量 Topic。设备须通过 USB 配套软件设置 CAN 通信、两个 ID 和主动输出项，保存重启后接入；四元数关闭，当前姿态来自 Euler。BSP 的 monitor 每轮休眠 1 ms，接收槽池 16 帧，每轮最多处理 16 帧；实际调度与丢帧须实测。`big_yaw_time_sync` 不发布，因为 CAN 没有此字段。该产品频率取代旧双板的 1000 Hz 设置，具体分组见主工程 `docs/single-board-bringup.md`。

通用实例示例，`can` 取实际 BSP 注册名：

```yaml
- id: dm_imu
  module: GUET-PLDX/DmImu
  args:
  - can: can3
  - param:
      rotation: '{1.0F, 0.0F, 0.0F, 0.0F}'
      gyro_topic_name: "dm_gyro"
      accl_topic_name: "dm_accl"
      quaternion_topic_name: "dm_quaternion"
      euler_topic_name: "dm_euler"
      temperature_topic_name: "dm_temperature"
      can_id: 0x001
      mst_id: 0x011
      poll_period_ms: 0 # 设备已配置主动上报
      online_timeout_ms: 100
      attitude_source: DmImu::AttitudeSource::EULER
```

替换 ImuLink 时将四个测量 Topic 名改为对应消费者使用的名字，并移除同名旧发布者。大 Yaw DM4310 的控制请求 ID 为 `0x011`（反馈 ID 为 `0x021`），在单板产品中接 CAN2；本模块选择 CAN3 和 `0x70/0x71`。若重新分配网段，须核对 IMU 默认数据 ID `0x011` 与该电机控制 ID 的冲突。

## 验证

在 BSP 根目录执行：

```sh
cmake -S Modules/GUET-PLDX/DmImu -B build/dm_imu_host -G Ninja \
  -DLIBXR_SOURCE_DIR="$PWD/Middlewares/Third_Party/LibXR"
cmake --build build/dm_imu_host -j 8
ctest --test-dir build/dm_imu_host --output-on-failure
python3 tools/lint_member_order.py
```

测试覆盖量程端点、欧拉角顺序、14 位四元数边界、命令字节序、ACK、无效 CAN 帧、安装旋转、Topic payload / 原始接收时间戳、轮询与发送失败重试、独立测量超时、延迟队列、溢出、主动接收模式，以及模拟 1000 Hz 四类数据连续上报和 3 ms 处理间隔。尚需实机验证 CAN 接线、配置、实际四元数打包与安装方向。
