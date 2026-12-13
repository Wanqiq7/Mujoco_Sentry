# 工程目录

仿真源码、运行资源和外部依赖分开管理。`bin/sentry-sim` 按 `launch.yaml` 选择是否启动 ROS 2 导航，两种运行方式共用同一个仿真会话和控制逻辑。

| 目录 | 职责 |
| --- | --- |
| [`native/app/`](app/) | 统一启动入口、独立仿真窗口，以及共用的参数解析和应用装配 |
| [`native/simulation/`](simulation/) | `Session`、模拟电机反馈、CAD/MJCF 模型生成、接触、雷达和SDL2 手柄接入与映射 |
| [`native/firmware/`](firmware/) | Linux 上的固件任务调度、LibXR 时间适配和构建期控制配置提取，不存放实车控制算法 |
| [`native/ros/`](ros/) | C++ ROS 2 节点、传感器发布、导航接管和视图 |
| [`ros/`](../ros/) | 可选导航集成的 launch、进程编排和 ROS Python 节点 |
| [`assets/`](../assets/) | CAD/网格、MJCF 场景模板和地图、雷达扫描资源及 GPU worker；保留运行时资源路径 |
| [`config/`](../config/)、[`scripts/`](../scripts/) | 仿真参数、启动与场地转换工具 |
| [`third_party/`](../third_party/) | GLFW 和依赖来源说明 |

从 [`simulation/session.cpp`](simulation/session.cpp) 可以追踪两端如何接起来：会话构造共享的 `Gimbal`、`Chassis<Omni>` 和 `PowerControl`，通过 `SimMotor` 交换 MuJoCo 的关节反馈与力矩。

## 固件联调

首次构建显式选择已准备好的固件工程（已有 MuJoCo SDK 等仿真依赖）：

```sh
PLDX_SOURCE_DIR=/path/to/PLDX_Template_mc02 ./build.bash
./run.bash --headless --no-lidar --duration 2 --move-profile step --csv output/step.csv
```

- **改代码**：`Chassis`、`CMD`、`PowerControl`、`RMMotor`、`Motor`、`Referee`、`SuperPower`、`Gimbal`（含 PRBS）直接使用固件工程的 `Modules/GUET-PLDX/`；LibXR 来自 `Middlewares/Third_Party/LibXR/`。修改后重跑 `./build.bash` 并重启仿真。
- **改控制参数**：改固件 `User/RobotConfig/sentry.yaml` 再重编。增益、算法、软件保护和功率配置中列入白名单的字段在构建时提取；缺少必需字段或格式不支持时构建失败。场景输入仍决定运行时的手动、导航或巡逻等模式。
- **改底盘几何**：标称轮半径和轮心距与其他共享配置在构建时从同一份正式 YAML 一次读取。实际接触半径由仿真模型定义，修改标称值不会改变模型。实验模式可单独覆盖标称轮半径。
- **改模型**：改仿真 CAD/MJCF 或仿真模型配置，不改实车 YAML 来驱动仿真模型。减速比、质量、惯量、关节零位、机械行程和静态功率损耗由仿真提供。仿真用自身关节范围和保护窗口，不把实车 YAML 中的机械限位当控制参数导入。
- **跑对照**：默认启用功率裁剪；缺省裁判输入时验证离线策略；追加 `--referee-power-w 45 --referee-buffer-j 30` 则验证指定有效输入下的策略，不模拟整套裁判系统。启动参数仅用于运行设置，不能直接覆盖共享参数。CSV 或媒体的 `.run.txt` 记录输入与配置。仿真结果不是实车实测。

安装包不要求固件 checkout。依赖及源码来源见 [`third_party/SOURCES.md`](../third_party/SOURCES.md)。

`build*/`、`dist/`、`output/` 和 `renders/` 是本机构建、安装或运行产物，不属于源码布局。
