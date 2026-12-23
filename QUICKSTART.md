# MuJoCo 仿真：从构建到部署

已有安装包时直接看第 4 节。开发时在工程根目录运行以下命令。

## 1. 构建

在兼容的 Linux x86-64 主机准备 CMake ≥ 3.22、Ninja、C++20 编译器、MuJoCo 4.1.0 C SDK、TinyXML2、yaml-cpp、libpng、SDL2、X11、EGL/OpenGL 开发库和 ffmpeg。统一构建还需要 ROS 2 Jazzy、导航安装和官方 XRobot 1.0.1。固件固定在 `firmware/`；其他路径可通过 `MUJOCO_ROOT`、`ROS_SETUP` 和 `NAVIGATION_PREFIX` 设置。

默认构建会在 `~/.local/opt/mujoco-lidar-venv/bin/python` 中预编译 GPU 内核。该解释器独立于 ROS 的系统 Python。已验证的构建依赖可按以下命令安装，另需 zlib 开发库。

```sh
python3 -m venv ~/.local/opt/mujoco-lidar-venv
~/.local/opt/mujoco-lidar-venv/bin/python -m pip install 'warp-lang==1.20.0' 'mujoco-lidar==0.3.5' 'mujoco==4.1.0' 'numpy==2.5.5'
```

已有环境可用 `MID360_PYTHON=/path/to/python ./build.bash` 指定。仅需 CPU 时用 `SENTRY_MID360_GPU=OFF ./build.bash` 跳过 Warp 构建。新装的仅 CPU 包默认选择 CPU。升级安装保留原配置，开发入口仍读取源码配置，需要时加 `--lidar-backend cpu`。

首次检出后，先运行恢复脚本。仿真仓使用 SHA-256，固件仓使用 SHA-1，因此用 `firmware.revision` 固定固件提交。脚本会恢复该提交、LibXR 和锁定的第三方模块。已有固件版本不符时脚本会停止，保留原目录。日常修改固件后直接运行构建命令。

本次验证使用导航 `Wanqiq7/Pldx_ws@da117b98` 及其通信桥子模块 `GUET-PLDX/ROS2_LIBXR@74bd317`。先按导航仓说明初始化子模块并完成构建。如果导航工作区位于自定义目录，请将 `NAVIGATION_ROOT` 指向其根目录，将 `NAVIGATION_PREFIX` 指向该目录下的 `install/`。

```sh
./scripts/restore-firmware.bash
./build.bash --clean    # 首次验证或排除旧缓存
./build.bash            # 日常增量构建；无修改时应无编译任务
```

检查日志中的实际源码路径和末尾 `Ready`。程序安装到 `dist/sentry/`。官方生成的完整整车应用运行在独立的 `sentry-firmware` 进程，与 GUI/ROS 共享同一闭环。修改 `firmware/` 内源码或 YAML 后重新构建并启动即可，更新应用内部字段不需要维护仿真参数提取器。部署时不需要源码或 XRobot。

## 2. 启动与切换模式

```sh
./run.bash --headless --no-lidar --duration 1 --csv output/run.csv
./run.bash              # 默认窗口；Esc 退出
./run.bash --help
```

第一条命令在导航关闭时应返回含 `"steps":1000` 的 JSON 和退出码 0。窗口需要可用的 X11 显示与 OpenGL 驱动。如果配置选用 Warp 而宿主没有兼容的 CUDA 驱动或 sm_89 GPU，改用 `./run.bash --lidar --lidar-backend cpu` 或 `./run.bash --no-lidar`。

- `config/launch.yaml`：`gui.enabled` 控制窗口，`navigation.enabled` 控制导航，`duration` 是可选的仿真秒数。两个开关独立，同一构建可跑四种组合。启用导航前可设置 `NAVIGATION_PREFIX`，启用后用 `./run.bash --headless --preflight` 检查环境；详见 [ROS 说明](scripts/ros-readme.md)。
- `config/simulation.yaml`：模型、环境和运行参数。`--launch-config`、`--config` 分别选择两个文件，显式相对路径从当前工作目录解析。**本次命令行参数 > 选定文件 > 程序默认值**。`--gui`、`--headless` 和 `--duration` 均不回写。
- `config/launch.yaml` 的 `experiment.enabled` 仍可选择 `experiment.yaml` 中的导航场景实验；正式固件参数覆盖已取消，`nominal-wheel-radius` 会被拒绝。

### RMUC 隧道导航实验

`tunnel-time-v1` 使用连续 SMAC 代价、行驶和过洞估时、栅格中心 ESDF、出洞后有限次数的绕行复查和左上隧道向东入口制动。ROGMap 保持 5 cm，`cruise_mps` 只用于估时。反向过洞时间沿用正向估计。入口制动使用 Point-LIO 与 GICP 定位得到的底盘横向位移和速度。

普通导航和 `tunnel-time-v1` 共用导航工作区安装的 `minco_planner`，请先更新导航工程并构建，再运行 `./build.bash`。用 `./run.bash --headless --scene rmuc-2026 --phase full --preflight` 检查日志中的 `mode=experiment`、`rmuc-navigation=tunnel-time-v1` 和 `install/minco_planner/lib/libminco_planner.so`。运行目录的 `run.json` 和 `navigation.yaml` 分别记录实验配置和执行器参数。

### 自由导航与速度场

```bash
SENTRY_RMUC_TRAFFIC=convoy SENTRY_RMUC_AVOIDANCE=full ./run.bash --scene rmuc-2026 --phase full --gui --rviz --lidar-backend warp --no-gamepad
```

在 RViz 手动给 Goal。导航工程 `src/navigation/navi2_bringup/params/sentry1.yaml` 的 `planner.dynamic_avoidance.visualize` 默认为 `true`。改为 `false` 并重启可关闭发布。只想隐藏图层时，取消勾选 RViz 中的 `Dynamic tracks and velocity field`。速度场来自规划时的动态目标，空闲或目标静止时可能没有彩色栅格。

## 3. 观察、重置和重新启动

窗口中空格暂停或继续，暂停时 `N` 前进一步（1 ms），`,` / `.` 调速，`U` 切换不限速与实时。`--rate 0.5` 慢放，`--rate 2` 加速，`--rate 0` 不限速；倍率不改变物理步长。

`--viewer-fps 60` 设置窗口刷新目标，默认 60 Hz，可设为 1–240 Hz；它独立于控制与物理频率，也独立于离线视频的 `--fps`。ROS 窗口由独立 OpenGL 线程绘制最新场景快照，慢帧不会排队阻塞物理积分。实际帧率仍受场景、雷达和宿主负载影响，退出日志同时记录窗口平均帧率与仿真倍率。

`R` 重建会话，逻辑时间归零，清空输入并恢复初始随机状态，仍使用启动时的模型和配置。运行时改文件不会热更新。**要应用新配置，请退出后重新启动**。ROS 也可用 `/sim/reset` 重置；各轮输出分别保存在运行目录及其 `epoch-001` 等子目录中。

导航阶段加 `--rviz` 后，在 **Sentry Navigation** 面板查看执行器、目标、手柄接管状态及结果。点击 **Pick goal on map** 或工具栏 **Navigation Goal**（G），拖动鼠标设置目标及朝向；也可输入 X/Y（米）和 Heading（度），点击 **Send goal**。**Cancel goal** 取消当前目标和待发送的替换目标。地图选点要求 Fixed Frame 为 `map`；状态断流时控制按钮自动禁用。

## 4. 搬移安装包

复制整个 `dist/sentry/`，保留权限、相对链接和许可文件。从安装目录外的可写目录执行：

```sh
APP='/opt/sentry'       # 换成实际安装位置
"$APP/bin/sentry-sim" --headless --duration 1 --lidar --lidar-backend cpu --csv run.csv
```

安装入口默认读 `share/sentry/config/`，开发入口读工程的 `config/`，两者各自修改、重启生效。基础 CPU 无界面运行不需要源码、ROS 或 Python。目标机须具备兼容的 Linux ABI、glibc、`/bin/sh`、`dirname`、`/proc` 和可写临时目录。图形、Warp 和导航的额外条件见随包 `DEPLOYMENT.md` 或[部署指南](scripts/deployment.md)。
