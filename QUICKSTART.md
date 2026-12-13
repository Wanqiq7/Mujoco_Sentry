# MuJoCo 仿真：从构建到部署

已有安装包时直接看第 4 节。开发时在工程根目录运行以下命令。

## 1. 构建

在兼容的 Linux x86-64 主机准备 CMake ≥ 3.22、Ninja、C++20 编译器、MuJoCo 4.1.0 C SDK、TinyXML2、yaml-cpp、libpng、X11、EGL/OpenGL 开发库和 ffmpeg。统一构建还需要 ROS 2 Jazzy、已构建的导航安装目录及依赖齐全的正式工程。两个窗口共用 SDL2，构建时需要 SDL2 开发库。路径不同时，先按 `./build.bash --help` 设置 `PLDX_SOURCE_DIR`、`MUJOCO_ROOT`、`ROS_SETUP` 和 `NAVIGATION_PREFIX`。

```sh
./build.bash --clean    # 首次验证或排除旧缓存
./build.bash            # 日常增量构建；无修改时应无编译任务
```

检查日志中的实际源码路径和末尾 `Ready`。程序安装到 `dist/sentry/`，安装时只补齐缺失的运行配置。共享模块（含 Gimbal 与 PRBS）直接使用正式工程的 `Modules/GUET-PLDX/`，缺少源码或接口不兼容时构建失败。正式基准随构建交付，更新正式配置需要重新构建。

## 2. 启动与切换模式

```sh
./run.bash --headless --no-lidar --duration 1 --csv output/run.csv
./run.bash              # 默认窗口；Esc 退出
./run.bash --help
```

第一条命令在导航关闭时应返回含 `"steps":1000` 的 JSON 和退出码 0。窗口需要可用的 X11 显示与 OpenGL 驱动。如果配置选用 Warp 而宿主没有 CUDA 和对应 Python 环境，改用 `./run.bash --lidar --lidar-backend cpu` 或 `./run.bash --no-lidar`。

- `config/launch.yaml`：`gui.enabled` 控制窗口，`navigation.enabled` 控制导航，`duration` 是可选的仿真秒数。两个开关独立，同一构建可跑四种组合。启用导航前可设置 `NAVIGATION_PREFIX`，启用后用 `./run.bash --headless --preflight` 检查环境；详见 [ROS 说明](scripts/ros-readme.md)。
- `config/simulation.yaml`：模型、环境和运行参数。`--launch-config`、`--config` 分别选择两个文件，显式相对路径从当前工作目录解析。**本次命令行参数 > 选定文件 > 程序默认值**。`--gui`、`--headless` 和 `--duration` 均不回写。
- 默认 `experiment.enabled: false`，忽略实验文件。仅在设为 `true` 时读取所选启动文件旁的 `experiment.yaml`。可将文件中的 `{}` 替换成 `nominal-wheel-radius: 0.071`（米），其余字段继承正式基准，模型半径独立。启动日志应从 `mode=baseline`、`overrides=0` 变为 `mode=experiment`、`overrides=1`。非法覆盖会阻止启动。用日志核对配置路径，使用 CSV 时还可查看同名 `.run.txt`。

## 3. 观察、重置和重新启动

窗口中空格暂停或继续，暂停时 `N` 前进一步（1 ms），`,` / `.` 调速，`U` 切换不限速与实时。`--rate 0.5` 慢放，`--rate 2` 加速，`--rate 0` 不限速；倍率不改变物理步长。

`R` 重建会话，逻辑时间归零，清空输入并恢复初始随机状态，仍使用启动时的模型和配置。运行时改文件不会热更新。**要应用新配置，请退出后重新启动**。ROS 也可用 `/sim/reset` 重置；各轮输出分别保存在运行目录及其 `epoch-001` 等子目录中。

## 4. 搬移安装包

复制整个 `dist/sentry/`，保留权限、相对链接和许可文件。从安装目录外的可写目录执行：

```sh
APP='/opt/sentry'       # 换成实际安装位置
"$APP/bin/sentry-sim" --headless --duration 1 --lidar --lidar-backend cpu --csv run.csv
```

安装入口默认读 `share/sentry/config/`，开发入口读工程的 `config/`，两者各自修改、重启生效。基础 CPU 无界面运行不需要源码、ROS 或 Python。目标机须具备兼容的 Linux ABI、glibc、`/bin/sh`、`dirname`、`/proc` 和可写临时目录。图形、Warp 和导航的额外条件见随包 `DEPLOYMENT.md` 或[部署指南](scripts/deployment.md)。
