# MuJoCo 哨兵仿真（C++）

在 Linux 上直接实例化实车的 `Gimbal`、`Chassis<Omni>`、`CMD` 和 `PowerControl`，以 CAD 机械参数驱动 MuJoCo。控制与反馈为 1 kHz，默认每控制周期执行十个 0.1 ms 接触/物理子步。巡逻、移动、小陀螺、输入整形、任务睡眠和遥测均跟随仿真时间。

## 构建与启动

需要 CMake ≥3.22、C++20 编译器、Ninja、独立 MuJoCo 4.1.0 C SDK、TinyXML2、yaml-cpp、libpng、OpenGL/EGL、X11/XTest 开发库和 ffmpeg。GLFW、LibXR 与控制模块源码已随工程提供。当前 Linux 桌面通过；图形驱动由宿主提供。

```sh
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DMUJOCO_ROOT="$HOME/.local/opt/mujoco-4.1.0"
cmake --build build --parallel 6
ctest --test-dir build --output-on-failure
./build/sentry-sim
```

构建、CTest、模型生成、运行和安装均不调用 Python 或 XRobot 生成器。默认采用固定控制源码快照；显式开发模式使用固件权威源：

```sh
cmake -S . -B build-local -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DPLDX_SOURCE_DIR=/path/to/PLDX_Template_mc02
cmake --build build-local --parallel 6
```

维护者先在固件工程修改及验证模块，再运行 `scripts/refresh-control-snapshot /path/to/PLDX_Template_mc02` 显式同步。不要在仿真快照中独立维护控制补丁。实际源码 SHA256 随构建生成；配置和源码哈希随 CSV/媒体写入 `.run.txt`。来源见 [third_party/SOURCES.md](third_party/SOURCES.md)。

## 批量、模型、媒体与诊断

```sh
# 无 DISPLAY 数值批量
./build/sentry-sim --headless --duration 10 --variable-rotor --rotor-seed 1 --csv output/rotor.csv
# 13° 坡面门槛：净漂移 <4 cm，拟合漂移速度 <4 mm/s
./build/sentry-sim --headless --duration 10 --slope-angle 13 --chassis-spin -6 --check
# 世界系移动与理想参考回放
./build/sentry-sim --headless --move-profile square --move-duration 8 --duration 10
./build/sentry-sim --mode kinematic --variable-rotor
# 包内 CAD 原始网格生成；--model-dir 可选择另一份相同装配的 CAD
./build/sentry-sim --generate-only --full-mesh --xml output/sentry.xml
# EGL 离屏渲染，无需窗口；视频尺寸须为偶数
./build/sentry-sim --duration 2 --camera top --snapshot-dir output/frames \
  --render-video output/patrol.mp4 --csv output/patrol.csv
```

复用 `--xml` 时，模型的地形参数必须与当前配置一致，否则程序明确报错；用 `--rebuild-xml` 更新视觉模型和接触地形。

所有既有 CLI 名称保留；`--sentry-yaml` 现在是 `--config` 的兼容别名，读取本工程的独立仿真配置，不再读取固件实例 YAML。完整参数见 `--help`，默认值在 [config/simulation.yaml](config/simulation.yaml)。质量、质心、惯量和装配从 CAD 读取；接触、增益、运动周期、执行器限值单独配置。总功率裁剪默认关闭，可用 `--power-clipping` 开启。`--contact-step` 可诊断更小接触子步，必须整除 1 ms 且不大于 0.1 ms。

`--slope-angle` 将机器人放在主坡中段，适合重复漂移诊断；从出生点驶上坡台请使用移动剖面或 WASD。CSV 保持原 36 列；`force_saturated`、`yaw_torque_saturated` 分别来自共享模块的平移力与偏航力矩限幅；功率为各轮机械功率绝对值之和，补偿列表示需求而非最终接触力。

## 窗口操作

| 操作 | 行为 |
| --- | --- |
| W/S、A/D | 世界系 ±X、±Y 按住移动；斜向归一化，反向抵消 |
| Q | 基础/冲刺速度 |
| P 或空格 | 暂停/继续 |
| R | 重置物理、控制、输入和随机状态，保留窗口及配置 |
| O | 定速小陀螺 0 / 3 / 6 / −4 rad/s |
| X | 变速小陀螺 |
| F、M | 冻结巡逻、切换动力学/理想回放 |
| C、L、B | 耦合前馈、Pitch 机械限位、坡度补偿 |
| H、G | 左状态面板、右六组波形；标题可点击，右侧可滚动 |
| T、V | 扫掠拖尾、相机预设 |
| 鼠标左拖/右拖/滚轮 | 旋转/平移/缩放相机 |
| 逗号、句号 | 降低/提高仿真倍率 |
| Esc | 关闭并保存 CSV |

失焦、暂停、重置时撤销移动请求，仍按住的方向键需要释放再按。松键后实际速度按动力学制动。窗口标题显示仿真时间与移动请求；面板分别展示请求、指令和实测速度。波形及三维补偿箭头通过公开模块诊断接口获取数据。

## 可移动安装

```sh
cmake --install build --prefix "$PWD/dist/sentry-linux"
# 整个目录可移动，路径可含空格
./dist/sentry-linux/bin/sentry-sim --headless --duration 1
```

安装包含启动器、C++ 程序、CAD/模型、配置、非系统动态库、ffmpeg 及许可证。启动器相对查找资源/库/工具；不需要原 CAD 目录、固件目录、Python 环境或联网。系统 glibc/内核及 GPU 驱动由宿主提供，因此这是当前 Linux ABI 的可移动目录，不承诺跨发行版或架构运行。

验证与已知限制见 [validation/acceptance.md](validation/acceptance.md)。设计、领域定义及验收工单分别见 [docs/cpp-rewrite-design.md](docs/cpp-rewrite-design.md)、[CONTEXT.md](CONTEXT.md)、[.scratch/cpp-rewrite/issues](.scratch/cpp-rewrite/issues)。
