# 工程目录

GUI、ROS 与无界面通过 `native/full/session.cpp` 使用同一个完整固件会话。

| 目录 | 职责 |
| --- | --- |
| `native/app/` | 启动、显示、暂停、单步及运行设置 |
| `native/full/` | 官方整车生成入口、虚拟板级资源、UDS、设备协议及共享仿真会话 |
| `native/firmware/` | Linux 协作调度及 LibXR 时间适配 |
| `native/simulation/` | CAD/MJCF、接触、雷达、手柄和物理资源 |
| `native/ros/`、`ros/` | ROS 节点、传感器、进程编排和导航请求 |
| `firmware/` | 独立固件仓库，唯一开发目录 |
| `config/virtual_mc02.yaml` | 虚拟设备的物理接线、机械减速比和编码器零位 |

修改正式参数或业务模块只需在 `firmware/` 开发，运行 `./build.bash` 并重新启动。
参数解释和应用装配由官方 XRobot 负责。物理模型与软件标称值分别维护，
没有运行时正式参数覆盖。构建和部署边界见 [完整闭环说明](full/README.md)。

固件独立检出到工程根目录下的 `firmware/`。首次构建前，在根目录执行
`./scripts/restore-firmware.bash`，按 `firmware.revision` 恢复固件和依赖。
升级固件时先发布固件提交，再更新版本文件并重新验证整车闭环。

本机验证：

```sh
ctest --test-dir build --output-on-failure
ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 tests/sensor_timing_test.py output/sensor-timing --gui --scene flat --lidar-backend cpu
```

ROS 检查需 source Jazzy 和导航消息包，输出目录必须不存在。
模型、运行依赖和正式应用二进制随部署包交付，运行时不需要固件源码。
