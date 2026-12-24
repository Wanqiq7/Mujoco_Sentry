# 完整固件闭环

此路径直接编译官方 XRobot 生成的整车入口，包括底盘、云台、接收机、发射机构和上位机通信模块。
桌面 GUI、ROS 和无界面 Session 共用这个固件进程；不再在窗口进程内手工装配控制模块。

在工程根目录构建、测试并安装：

```sh
./build.bash --full-firmware
```

固件独立检出到工程根目录下的 `firmware/`。首次构建前，在根目录执行
`./scripts/restore-firmware.bash`，按 `firmware.revision` 恢复固件和依赖。
升级固件时先发布固件提交，再更新版本文件并重新验证整车闭环。

默认接收机保持在线，SC 位于安全档。运行 5 秒并输出 CSV：

```sh
dist/full-firmware/bin/sentry-full-sim --steps 5000 --csv output/full-safe.csv
```

CSV 输出文件必须不存在；模型和虚拟接线从安装包读取。安装包包含运行库和 CAD 资源，
运行不需要固件目录、XRobot、SDK、ROS 或显示服务器。

用遥控器输入脚本测试拨杆切换及断流。以下时间均为 1 ms 步编号：

```yaml
- {step: 0, switch-c: 1024}       # 中位
- {step: 1600, switch-c: 1694}    # 下位：自瞄就绪，无视觉目标时不拨弹
- {step: 4300, switch-c: 353}     # 上位：巡逻，发射安全
- {step: 4700, switch-c: 1024}    # 中位：COMMON，发射安全
- {step: 4900, online: false}
```

保存为 `receiver.yaml`，执行：

```sh
dist/full-firmware/bin/sentry-full-sim --receiver-script receiver.yaml \
  --steps 5500 --csv output/full-cycle.csv
```

脚本只产生 SBUS 设备输入，不直接调用 CMD 或发射模块。拨杆动作由正式应用自己的事件绑定解释。
固件自身初始化需要约 1.14 秒仿真时间；测试输入预留了启动时间。

可以用 `--pace 1` 按实时节奏推进；默认不限速。运行速度不改变物理步长。
测试中的暂停通过停止发送单步请求实现。独立台架命令行未集成按钮；
正常 `./run.bash` 桌面和 ROS 窗口支持空格暂停、N 单步、R 完整重置。
Reset 会重启固件进程并恢复物理世界，保留启动时配置。

## 边界与实现

- `sentry-full-sim` 独占 MuJoCo，`sentry-firmware` 运行整车应用。
- 两进程通过本机 UDS sequenced-packet socket 交换带版本和步号的消息。每个步号只接收一次。
- 每步先采样、注入设备输入，再执行该时刻全部就绪任务，收集输出，最后推进物理世界。
- LibXR 时间、Sleep 和信号量等待受逻辑时间驱动；仿真所有者的通信超时采用宿主机时间。
- 应用线程采用确定的协作调度。这不复现 STM32 的抢占、总线仲裁、ISR 延迟或电气特性。
- 正式参数由整车 YAML 和官方生成器提供，路径中没有共享参数覆盖或二次字段提取器。
- `config/virtual_mc02.yaml` 定义物理接线、编码器方向、减速器和机械零位。
  调整设备地址或实体接线需要对应调整这份硬件配置。
  小 Yaw 在 CAD 机械中位的原始编码器读数为 `4.78755426 rad`，由虚拟接线显式提供；
  固件按自身的 `syaw_zero` 解释读数。更改固件标定后需核对虚拟硬件，两者不自动互相覆盖。
- 虚拟设备覆盖当前用到的 RM/DM CAN 电机、BMI088 SPI、CAN IMU 和 SBUS UART。
  GUI/ROS 通过正式 HostData 报文送入导航和折展请求，姿态请求不生成 Talos 视觉目标。
  `--referee-power-w` 与 `--referee-buffer-j` 生成正式裁判帧。
  独立台架不注入上述上游消息。
- 蜂鸣器、灯带和加热 PWM 接收正式应用写入，未建立声、光、热物理模型。
  数据库使用每次启动清空的内存闪存。
- 三个发射机构转子是简化的有惯量转动关节，包含力矩与转速反馈，没有弹丸或弹道模型。
  模型参数尚未通过实际测量标定，测试结果不能直接视为实车性能。
- 官方驱动的 BMI088 启动频率告警原样保留；稳定采样后输出正常。

生成规则位于固件的 `tools/generate_application.py`。它调用 XRobot 的 `generate` 接口，
在生成锁内将同一份头文件保存为构建目录快照，防止另一个构建切换产品时覆盖本次编译输入。
固件构建脚本使用相同入口，并在编译期间持有生成锁。
两个工程的开发源码仍须在构建时保持稳定。

## 验证

```sh
ctest --test-dir build-full --output-on-failure
```

自动回归启动真实生成应用，验证：

- SBUS 输入经过正式接收机、CMD 和事件绑定选择自瞄就绪、巡逻和安全档；
- 自瞄档摩擦轮稳定转速、无视觉目标时不请求发射（可有微小位置保持力矩）、巡逻档拨弹力矩为零且摩擦轮制动、遥控断流后驱动力矩归零；
- 两次新进程的 5,500 步物理轨迹逐点一致；
- 宿主机人为等待不改变固件逻辑时间和输出序列；
- 重复步号使应用失败退出。

主构建不再使用 `export_control.cpp`、`imported_control.hpp` 或
`nominal_geometry.hpp`。正式控制参数无法通过仿真启动参数覆盖。

ROS 的 `/sim/firmware/tasks` 和 CSV 的 `firmware_tasks` 报告当前固件任务数。
控制器未通过外设协议公开的内部目标、预测功率等诊断记为 NaN，避免把物理测量冒充控制器状态。
四关节姿态请求只使用折叠分量生成正式折展输入；Yaw/Pitch 分量不转成视觉目标。
关节分配、限位、模式和联锁均由固件决定。当前 ROS 姿态接口不能用作外部目标跟踪接口。
不再支持强制关节目标、关闭软件保护或理想运动学回放；旧隧道通过率需要重新评估。
姿态适配中 CAD 折叠关节的展开目标为 `-1.6 rad`（TOP），折叠目标为 `-0.05 rad`（BOTTOM）。
自动过洞时，固件先对齐大小 Yaw，再按折叠轴反馈补偿 Pitch。折叠电机目标为 `0.075 rad`，在端点容差内给连杆留出间隙。出洞升至 TOP 后恢复原云台模式。
`full-startup-flat` 和 `full-startup-rmuc-2026` 回归覆盖启动无输入、ROS 展开请求、
完整重置以及折叠后重新展开，检查实际关节和底盘位移。
测试代理检查 Session 真实 UART 输入后原样转发给完整固件，断言默认 SBUS 档位与零摇杆，
并拒绝任何由姿态请求生成的视觉帧；同时检查启动和两次 Reset 后的大 Yaw 世界转速约 90°/s、
小 Yaw 与 Pitch 往复运动及折展响应。

ROS Reset 监督进程保存模型、虚拟接线和固件可执行文件的启动快照；会话重建不重新读取它们。

## 手动对比 LibXR 系统层

默认构建使用 Linux 系统层。候选构建只编译整车固件，沿用同一份固件锁定的 LibXR
子模块，仅从相邻仓库引入 `../LibXR/system/mujoco`。按上文恢复固件并保存
`receiver.yaml` 后，在工程根目录执行以下命令。每次运行都会创建新的构建和输出目录。

```sh
work=$(mktemp -d)
cmake -S native/full -B "$work/linux" -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="${MUJOCO_ROOT:-$HOME/.local/opt/mujoco-4.1.0}"
cmake --build "$work/linux" --parallel 4 --target sentry-full-sim sentry-firmware
cmake -S native/full -B "$work/mujoco" -DCMAKE_BUILD_TYPE=Release \
  -DLIBXR_SYSTEM=mujoco -DSENTRY_MUJOCO_SYSTEM="$PWD/../LibXR/system/mujoco"
cmake --build "$work/mujoco" --parallel 4 --target sentry-firmware

FIRMWARE_A="$work/linux/sentry-firmware" FIRMWARE_B="$work/mujoco/sentry-firmware" \
  "$work/linux/sentry-full-sim" --firmware "$PWD/tests/full_firmware_compare.py" \
  --assets assets --wiring config/virtual_mc02.yaml --receiver-script receiver.yaml \
  --steps 5500 --csv "$work/compare.csv" </dev/null
```

`--firmware` 指定宿主启动的程序。这里由对比脚本把同一份输入逐步交给 Linux（A）
和候选（B），核对回复头、CAN 帧顺序与内容、各 UART 有效字节，再用 A 的回复推进物理世界。
出现差异时脚本报告首个不一致的步号和字段。验收要求进程正常退出并打印 `Compared 5500 steps`。
任务数单独统计，B 同步写日志且不轮询标准输入，预期比 A 少两个标准输入、输出任务。
此检查只覆盖上述拨杆和断流脚本下的通信输出，不验证固件内部状态或导航行为。

## 无手柄启动与巡逻

无手柄时，在线虚拟 SBUS 使用 SA 上、SB 中、SD 下，四个摇杆回中。SC 上档对应 AUTOPATROL，中档对应 COMMON，两档均保持发射安全。底盘保持 AUTONAV。

带雷达的 navigation 和 full 在每次启动和 Reset 后先利用上档的展开保持逻辑。折展编码器检测到回升行程时切到中档，最晚在 2 秒切换。这样可避免 COMMON 在俯仰 IMU 尚未摆正时捕获航向，引起大幅转动。机构展开时仍会有机械运动。4 秒后才启动定位。

Point-LIO 里程计连续至少 1 秒保持在 2 cm、0.5° 以内，同时 GICP 状态为 NORMAL、位姿可信、TF 未冻结且无待处理重置，定位位姿连续更新至少 1 秒后切回上档。数据间隔超过 0.2 秒重新计时。30 秒仍未就绪时告警并继续等待。放行后取消订阅，运行中定位波动不会反复切档。手柄、bridge、lio 和无雷达运行不使用此门控。

独立台架可用上述脚本的 `switch-c: 353` 验证巡逻，仿真不直接调用固件模式事件。

ROS 姿态节点仍报告其 CAD 通行姿态是否达到，但完整固件不接受任意 Yaw/Pitch 姿态目标。
因此折展成功不代表隧道对准或整条通行轨迹已经通过验收。
