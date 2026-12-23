# Sentry MuJoCo：独立部署

复制整个 `dist/sentry/` 目录，保留可执行权限、相对符号链接、资源和许可文件。目标机不需要仿真工程、正式工程、编译器、MuJoCo SDK 或原始 CAD 目录。安装目录可以只读；从可写工作目录运行，例如：

```sh
APP='/opt/sentry'
"$APP/bin/sentry-sim" --headless --duration 1 --lidar --lidar-backend cpu --csv run.csv
```

以上使用导航关闭的启动配置。即使没有 GPU、Python、ROS 和桌面，CPU 模式也能使用随包模型和扫描数据。无需扫描时可将 `--lidar --lidar-backend cpu` 换成 `--no-lidar`。正常结束的退出码为 0；标准输出 JSON 中 `duration_s` 为 1、`steps` 为 1000。启动日志在标准错误中，`run.csv.run.txt` 记录实际使用的参数。

## 资源和配置

- `bin/sentry-sim` 是公开入口。`libexec/`、`lib/`、`tools/` 提供内部程序、MuJoCo 和其他运行库、ffmpeg；`share/sentry/assets/` 包含模型、场景和传感器资源。不要只复制可执行文件。
- 部署入口默认读取 `share/sentry/config/`，开发入口 `./run.bash` 默认读取工程 `config/`。首次安装时从工程填入缺失文件；后续构建保留已有随包配置。复制前检查启动日志对应的文件，尤其是实验和导航开关。
- `launch.yaml` 选择界面、导航、实验模式和可选运行时长；`simulation.yaml` 管理仿真参数。`--launch-config` 和 `--config` 可分别指定文件，相对路径按调用者的工作目录解析。一次性 `--headless`、`--gui`、`--duration` 优先于文件，文件优先于程序默认值。
- 正式基准内置于程序，变更须重新构建并交付新程序。工程启动配置已开启 RMUC 2026 完整导航实验，部署时以随包文件为准。基准与实验共用导航安装中的 MINCO，需支持搜索时间戳、通行估时和格心采样。设置 `experiment.enabled: false` 可恢复基准，日志为 `mode=baseline source=embedded overrides=0`。仅在显式启用时读取所选 `launch.yaml` 旁的 `experiment.yaml`。例如仅写 `nominal-wheel-radius: 0.071` 时日志为 `mode=experiment source=embedded overrides=1`。其余标称参数继承基准，模型参数独立。重置沿用本次初始配置，退出并重新启动才会读取运行配置的修改。

## 宿主条件

| 功能 | 宿主需提供 |
|---|---|
| 基础无界面 / CPU 扫描 | 同架构、兼容 Linux ABI 与 glibc，动态加载器、`/bin/sh`、`dirname`、`/proc`、可写临时目录与输出目录。已验证 Ubuntu 24.04 x86-64，不保证跨架构或跨发行版。 |
| 窗口或离屏渲染 | 窗口需 X11、`DISPLAY` 与兼容 OpenGL 驱动；离屏图像和视频需可用的 EGL/OpenGL 实现。 |
| Warp 扫描 | CUDA 可用的 NVIDIA GPU、驱动、已安装 MuJoCo 与 `mujoco-lidar[warp]` 的 Python 环境。用 `--lidar-python /path/to/python` 或 `SENTRY_LIDAR_PYTHON` 指定解释器；不会自动切到 CPU。 |
| 导航 | ROS 2 Jazzy、Python 3、Bash、`ldd` 及兼容的导航安装前缀。启用 `navigation.enabled` 后通过 `--navigation-prefix /path/to/install` 指定，先用 `--preflight` 检查。仅安装前缀即可，不要复制指向原构建目录的失效链接。审计 Git 工作区时另需 Git。详见 `share/sentry/ROS.md`。 |
