# ET08A

XRobot 遥控模块，用于接收 ET08A 配套 RF206S 的总线输出。UART 接收和 SBUS 解码均位于 `ET08A.hpp`。模块在 Ozone 中显示 16 路 11 位通道、2 路数字通道和链路状态。未传 CMD 时只接码；传 CMD 时提交归一化输入、独立底盘／云台选择和构型请求。

## XRobot 配置

使用 XRobot 1.0.1 与 LibXR 2.0.1。给接收机分配独占的接收串口，模块会将串口设为 `100000 8E2`。反相信号由板载电路或串口硬件处理。

```yaml
modules:
- id: et08a
  module: GUET-PLDX/ET08A
  args:
  - uart: uart5
```

MC02 的 `P6` 遥控口经过板载反相电路接入 `UART5`。将 RF206S 第 6 个端口设为 `W.BUS`，按板上标识连接 `S`、`5V`、`GND`。

产品构造为 `ET08A(uart, &cmd)`。固定横移 CH4、前后 CH2、Yaw CH1（反向）、Pitch CH3（待硬件确认），SA–SD 对应 CH5–CH8。通道端点 353 / 1024 / 1694 和 2% 死区在头文件开头用 `ET08A_` 宏定义；通道分工在 `ParseRC()` 中标注。标定直接修改头文件。归一化使用中位两侧独立量程。原始值越界、无效两档开关、丢帧／失控保护和 100 ms 无信号均撤销控制。

UART 线程参照 DR16 的 `ThreadET08A()` → `ParseRC()` → `FeedRC()` 流程，先提交完整命令，返回后再触发 SC_UP／SC_MIDDLE／SC_DOWN 及 SD_UP／SD_DOWN 事件；`CheckoutOffline()` / `Offline()` 处理失联。所有事件绑定完成后由首次 `OnMonitor()` 开放控制，下一帧有效输入同步当前 SC/SD 档位；重连同样重放当前档。只接码的台架无需 CMD。SBUS 解码保留 25 字节拼帧、状态标志和重同步。

CMD 串行处理各输入线程的仲裁和发布。云台以互斥锁保护模式进入动作与控制计算，并读取包含命令、云台选择与视觉在线状态的最新完整快照，避免连续输入时异步订阅留下旧命令。SC 通过 EventBinder 切换云台模式；快照的 `control_mode` 只用于解释输入。事件回调读取最新快照后执行 `SetMode()`，命令先于事件到达的窗口保持原位置目标与输出。归一化手动快照继续允许既有视觉掉线回退。HostData 在释放状态锁后提交 CMD，避免同步反馈回调造成锁等待环。初始化后模块、CMD 和事件绑定具有应用全生命周期。

SA 上／下请求展开／折叠，SB 上／中／下请求 RELAX／FOLLOW／ROTOR。SD 上／下只选择底盘遥控／AUTONAV。SC 上档选择 COMMON、摩擦轮就绪并直接允许持续连发；中档选择 COMMON、摩擦轮安全并撤销开火许可；下档独立选择普通 AUTO_AIM、摩擦轮就绪，开火要求视觉有效及同帧开火建议。实际折展联锁与开火门控由本地 Chassis<Omni>、Gimbal、CMD 和发射机构执行。

## Ozone 观察

| 字段 | 说明 |
| --- | --- |
| `link_state_` | `ONLINE`、`FRAME_LOST`、`FAILSAFE` 或 `NO_SIGNAL`。启动和 100 ms 未收到合法帧均显示 `NO_SIGNAL`。 |
| `last_frame_` | 最近一帧的原始通道与状态标志。 |
| `last_frame_time_ms_` | 最近一帧的本地时间戳。 |
| `received_frames_` | 合法帧计数，包含带丢帧或失控保护标志的帧。 |
| `uart_config_result_` | 串口配置请求的返回值。 |

## 主机测试

```sh
test_dir=$(mktemp -d)
cmake -S . -B "$test_dir" -DLIBXR_SOURCE_DIR=/path/to/LibXR
cmake --build "$test_dir"
ctest --test-dir "$test_dir" --output-on-failure
```

UART 接收线程和重同步方式参考 [DR16](https://github.com/QDU-Robomaster/DR16)。SBUS 帧格式参考 [Bolder Flight Systems SBUS](https://github.com/bolderflight/sbus)。
