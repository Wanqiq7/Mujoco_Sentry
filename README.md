# MuJoCo 哨兵仿真（C++）

在 Linux 上直接运行官方 XRobot 生成的完整固件应用，由独立进程通过 UDS 与 MuJoCo 锁步交换外设输入输出。桌面窗口、ROS 和无界面共用这条控制路径，暂停、单步和倍速使用同一仿真逻辑时间。

## 构建与启动

首次检出后运行 `./scripts/restore-firmware.bash` 恢复配套固件和依赖。请先阅读[从构建到部署](QUICKSTART.md)，其中包含首次构建、日常增量、启动参数、重置和独立部署。工程目录与开发说明见 [native/README.md](native/README.md)。

## 批量、模型、媒体与诊断

```sh
# 无 DISPLAY 数值批量
./run.bash --headless --duration 10 --variable-rotor --rotor-seed 1 --csv output/rotor.csv
# 13° 坡面门槛：净漂移 <4 cm，拟合漂移速度 <4 mm/s
./run.bash --headless --duration 10 --slope-angle 13 --chassis-spin -6 --check
# 世界系移动与理想参考回放
./run.bash --headless --move-profile square --move-duration 8 --duration 10
./run.bash --mode kinematic --variable-rotor
# 包内 CAD 原始网格生成；--model-dir 可选择另一份相同装配的 CAD
./run.bash --generate-only --full-mesh --xml output/sentry.xml
# EGL 离屏渲染，无需窗口；视频尺寸须为偶数
./run.bash --duration 2 --camera top --snapshot-dir output/frames \
  --render-video output/patrol.mp4 --csv output/patrol.csv
```

复用 `--xml` 时，模型的地形参数必须与当前配置一致，否则程序明确报错；用 `--rebuild-xml` 更新视觉模型和接触地形。

模板场景、RMUC 2026 和 RMUC 2027 共用机器人模型、机械限位、椭球轮地接触和物理求解配置。
轮地接触使用 implicitfast 积分器和 elliptic 摩擦锥，Session 每步按轮轴校正摩擦切向。
滚子采用等效柔性接触，受压时接触阻抗逐渐增大。默认参数来自仿真对照，尚未用实车轮载和压缩量标定。
复用旧场景 XML 时请加 `--rebuild-xml` 更新接触参数。

`rolling-resistance` 现在表示无量纲滚阻系数 Crr，旧版将其作为额外的轮轴黏性阻尼。
滚阻力矩上限为 Crr × 轮半径 × 当前法向力，设为 0 可关闭接触滚阻。轮轴自身阻尼独立保留。
CSV 末尾的 `normal_rf_n`、`normal_lf_n`、`normal_lb_n` 和 `normal_rb_n` 分别记录右前、左前、左后和右后轮的瞬时法向力（N），采样间隔 5 ms。
运行 `ctest --test-dir build -R wheel-contact -V` 可按 1 ms 步长检查静载、平缓路面卸载、悬空滚阻、重置及两侧坡道通行。

```sh
./run.bash                         # 当前导航配置默认使用 RMUC 2026
./run.bash --scene rmuc-2026        # RMUC 地图及其默认出生位姿
./run.bash --scene rmuc-2027 --phase navigation --gui --rviz --lidar --no-gamepad
./run.bash --scene flat --phase bridge --headless --no-lidar --duration 10
```

`assets/worlds/scenes.yaml` 维护场景几何入口和默认出生位姿。`--world` 是 `--scene`
的别名，在独立和 ROS 启动时均生效。导航资源随所选场景解析。
仿真配置文件中的出生坐标可覆盖场景默认值，命令行 `--spawn-x`、`--spawn-y`、
`--spawn-z`、`--spawn-yaw` 优先级最高。导航和 full 默认选择 RMUC 2026，独立模式默认选择模板场景。

RMUC 2027 的地图来源、转换参数和通行限制见 [场地说明](assets/worlds/rmuc-2027/README.md)。

`--config`读取独立的仿真配置，不在运行时读取固件 YAML。控制策略使用固件生成入口中的完整正式配置，模型数值继续由仿真维护。默认启用功率裁剪，无指定裁判输入时走离线策略。公开启动入口不接受共享参数覆盖。`.run.txt` 记录本次运行的场景输入与配置。物理与控制周期固定为 1 ms（1 kHz），每周期刷新轮地接触并推进一次物理积分。

`--slope-angle` 将机器人放在主坡中段，适合重复漂移诊断；从出生点驶上坡台请使用移动剖面或 WASD。CSV 的 `force_saturated`、`yaw_torque_saturated` 分别来自共享模块的平移力与偏航力矩限幅，末列 `referee_power_online` 标识裁判功率信号状态；补偿列表示需求而非最终接触力。

面板 `Power` 和 CSV `power_w` 表示底盘预测净电功率：`2.78 + Σ(τᵢωᵢ + k₁|ωᵢ| + k₂τᵢ²)`，单位 W。计算使用最终输出的四轮轮端力矩和实际轮速，损耗系数与共享 `PowerControl` 一致（当前默认 `k₁=0.22`、`k₂=1.2`）。驱动功率为正，制动回馈功率为负，再加电机损耗和 2.78 W 静态损耗；净回馈时读数可以为负。该口径假设制动能量可回馈到公共母线，不包含云台耗电，也不是电源实测值。它与控制器限幅前的请求功率、限幅后的预测功率可能因最终力矩限幅、高速降额及采样时刻而不同。

## 窗口操作

| 操作 | 行为 |
| --- | --- |
| 手柄左摇杆 | 横移／前后归一化输入，对应固件 ET08A CH4／CH2；方向变换、速度和限幅由固件底盘控制器决定。 |
| 手柄右摇杆 | 左右同时送入固件底盘 Wz 和云台 Yaw（CH1 取负），上下送入云台 Pitch（CH3）；云台由固件积分控制。 |
| 手柄方向键上／右／下 | 对应 SB：RELAX／FOLLOW／ROTOR；ROTOR 转速与切换过程使用固件配置。 |
| 手柄 LB／RB | 对应 SD：底盘手动／AUTONAV；进入 AUTONAV 前双摇杆需回中。云台选择独立保留。 |
| 手柄 A／B | 对应 SA：展开／折叠；手动折展经过固件的底盘对齐与机构联锁。 |
| 手柄 X／Y | 对应 SC：云台 COMMON 手动／视觉自动。当前没有视觉目标输入时，按固件逻辑回退到右摇杆。 |
| W/S、A/D | 世界系 ±X、±Y 按住移动；斜向归一化，反向抵消 |
| Q | 基础/冲刺速度 |
| P 或空格 | 暂停/继续 |
| N、U | 暂停时单步、切换不限速与实时 |
| R | 重建窗口和仿真会话，清空输入与随机状态，沿用本次启动配置 |
| O、X | 请求普通导航／小陀螺，实际速度和切换由正式固件控制 |
| H、G | 左状态面板、右六组波形；标题可点击，右侧可滚动 |
| V | 相机预设 |
| 鼠标左拖/右拖/滚轮 | 旋转/平移/缩放相机 |
| 逗号、句号 | 降低/提高仿真倍率 |
| Esc | 关闭并保存 CSV |

`config/launch.yaml` 的 `gamepad.enabled` 统一控制两个场景、两种交互窗口，单次可用 `--gamepad` 或 `--no-gamepad` 覆盖。无窗口、离线渲染和模型生成默认不读取设备。无手柄时注入在线、摇杆回中的虚拟遥控输入（SA 上、SB 中、SC 上、SD 下）：底盘选择导航，发射安全。带雷达的无手柄 navigation 和 full 在展开期间切到 SC 中档，等 Point-LIO 静稳且 GICP 可信后才切回上档巡逻。Reset 重新等待。其他模式沿用上档启动。连接、恢复或重新聚焦后双摇杆需回中，首次接入为 RELAX，按方向键右／下选择 FOLLOW／ROTOR。接入后 WASD 不再提交底盘运动；暂停、失焦或断线提交遥控离线，恢复后重新回中并选择模式。遥控轴使用与 ET08A 相同的 1% 死区（构建时直接引用接收机模块的阈值）。

底盘手动／自动与云台手动／视觉是两个独立选择。AUTONAV 下全部遥控轴仍送入固件，导航速度无效时保持导航控制权并受控停车，恢复后自动采用新速度，按 LB 可切回遥控。ROS 窗口默认手柄路径同时保留导航目标，手动接管暂停执行，回中后按 RB 可从当前位置重新规划；`--ros-handover` 为相同路径的兼容别名。ROS 姿态请求仅转换为正式折展输入，不生成视觉目标；云台模式、瞄准和关节分配由固件决定。当前操作范围为底盘、云台和折展，不设置武器控制。

完整应用与入口回归使用 `ctest --test-dir build --output-on-failure`。物理状态、导航 UART、完整应用重复性和 ROS 传感器时序分别验证，详见 [完整闭环说明](native/full/README.md)。

重置复用启动时编译的模型和已读取的启动、仿真、实验及导航参数；退出后重新启动才会采用磁盘修改。独立窗口向同一份 CSV 续写，重置后仿真时间重新从零开始。ROS 模式将各轮输出分别保存在运行目录、`epoch-001` 等子目录。

失焦、暂停、重置时撤销移动请求，仍按住的方向键需要释放再按。松键后实际速度按动力学制动。窗口标题显示仿真时间与移动请求；面板分别展示请求、指令和实测速度。波形及三维补偿箭头通过公开模块诊断接口获取数据。

## 可移动安装

```sh
# 整个目录可移动，路径可含空格
./dist/sentry/bin/sentry-sim --headless --duration 1 --lidar --lidar-backend cpu
```

安装包含启动器、C++ 程序、CAD/模型、配置、非系统动态库、ffmpeg 及许可证。启动器相对查找资源/库/工具；不需要原 CAD 目录、固件目录或联网；默认 GPU 雷达使用随包安装的 C++ 模块与 Warp 原生库，需要兼容的 NVIDIA 驱动和 sm_89 GPU。用 `--lidar-backend cpu` 可纯 C++ 运行。系统 glibc/内核及 GPU 驱动由宿主提供，因此这是当前 Linux ABI 的可移动目录，不承诺跨发行版或架构运行。

随包 `DEPLOYMENT.md` 列出了基础运行和各项可选功能的宿主要求。ROS 2 Jazzy 导航联调的构建、安装和启动命令见 [ROS 使用说明](scripts/ros-readme.md)。

## MID360 激光雷达

车上的 MID360 默认启用。使用 MuJoCo-LiDAR 的原始 Livox 非重复扫描数据，
默认由进程内 C++ Warp/CUDA GPU 后端扫描：10 Hz，每帧 24,000 条射线，
有效距离 0.1–40 m。坐标原点是 CAD MID360 坐标原点，随其安装部件运动。
视图中的青绿色点是最新一帧有效回波；为了显示效率，最多绘制 2,000 点。
点云扫描随仿真时间推进，暂停停止更新，R 重置扫描序列。

```sh
./run.bash
./run.bash --headless --duration 1 --lidar-ply output/mid360.ply
./run.bash --lidar-backend cpu --headless --duration 1
./run.bash --no-lidar --headless --duration 1
```

`--lidar-ply` 导出结束时最新一帧的全部有效点（世界系、米），不是累计地图。
可在 `config/simulation.yaml` 设置 `lidar-enabled: false` 关闭扫描。
当前模型采用理想单回波几何扫描，不模拟材质反射率和强度。
独立模式每帧使用一个位姿，ROS 按 10 ms 分段采样，每段 2,400 条射线。机器人自身其他部件会产生正常遮挡。
复用旧 XML 时需要 `--rebuild-xml` 以加入 `mid360_site`。

`--lidar-backend warp` 在仿真进程中使用 C++、Warp 原生库和 CUDA Graph。
构建时从扫描数据生成方向表并预编译射线求交内核，运行时直接使用当前 MuJoCo 场景和采样位姿。
GPU 后端使用 `cuda:0`，当前安装包支持 `sm_89`。设备不可用时会明确报错。
`--lidar-backend cpu` 使用原生 C++ `mj_multiRay`。两种雷达后端在运行时均不需要 Python。
扫描数据来源、固定版本和校验值见 `assets/lidar/SOURCE`，MIT 许可证随资源安装。
