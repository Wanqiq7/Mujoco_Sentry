# 哨兵云台巡逻模式 —— MuJoCo 动态可视化

用 `sentry_real` CAD 动态模型在 MuJoCo 中复现 `PLDX_Template_mc02` 固件的
**世界系等速双 Yaw 巡逻**（`GimbalEvent::SET_MODE_AUTOPATROL`），并提供交互式三维可视化、
3D 叠加信息、实时曲线，以及离线视频/截图渲染。

当前已同步固件的三项优化：

- **Pitch 圆角三角波（梯形速度轮廓）**：Pitch 参考由正弦改为 80% 匀速巡航 +
  20% 抛物线换向，中段仰角带以稳定速率扫掠，不再在零位冲快、在峰值停留。
- **小 Yaw / Pitch 周期解耦**：Pitch 周期 1.15 s 与小 Yaw 1.5 s（30:23）、大 Yaw 4.0 s
  （80:23）互质，每圈经过同一方位角时对应不同 Pitch 高度，消除固定相位盲区。
- **变速小陀螺（ROTOR_VARIABLE）**：同向随机目标角速度 + 随机驻留 + 半余弦 C1 过渡，
  峰值角加速度受限；`VariableRotorProfile` 逐行移植自 `Omni.hpp`。

- **模型来源**：`navi_minco_bit_jazzy/src/nav-simulation/sentry_simulation/resource/models/sentry_real`
  （`360_asm.urdf` + STL，逐 link 质量/质心/完整惯量张量）
- **控制逻辑来源**：`PLDX_Template_mc02/Modules/GUET-PLDX/Gimbal/Gimbal.hpp`、
  `YawSmc.hpp`，参数来自 `User/RobotConfig/sentry.yaml`

## 目录

| 文件 | 作用 |
| --- | --- |
| `build_mjcf.py` | 从 CAD URDF/STL 生成 MuJoCo MJCF 模型 `assets/sentry_real.xml` |
| `patrol_controller.py` | 逐行移植固件巡逻规划器（含圆角三角波 Pitch）、`YawSmc` 滑模、Pitch 串级 PID、耦合前馈 |
| `chassis_rotor.py` | 逐行移植 `Omni.hpp` 的 `VariableRotorProfile`（变速小陀螺）及底盘参数解析 |
| `chassis_motion.py` | 全向轮运动学、解析四点轮地接触、力矩级 Omni 控制（速度/角速度/轮速环 + 力分配 + M3508 限幅） |
| `visualize_patrol.py` | 交互式 3D 查看器 + 离线视频/截图渲染 |
| `test_patrol_sim.py` | 一致性/动力学自检（含与编译版 `YawSmc.hpp` 的逐点比对） |
| `assets/sentry_real.xml` | 生成的 MuJoCo 模型（可 `--rebuild-xml` 重新生成） |
| `renders/` | 演示视频与预览图 |

## 环境

已在 **MuJoCo 4.1.0 + Python 3.12**（`/home/wanqiq/.local/share/mujoco/venv`）验证：

```bash
/home/wanqiq/.local/bin/mujoco-python visualize_patrol.py
```

依赖：`mujoco`、`numpy`、`glfw`（交互窗口）、`ffmpeg`（离线视频/截图）。
`scipy`/`matplotlib` 不需要。自检里的 C++ 一致性测试需要 `g++`（可编译 `YawSmc.hpp` 时启用，否则跳过）。

## 运行

### 交互式三维可视化

```bash
cd /home/wanqiq/Mujoco
/home/wanqiq/.local/bin/mujoco-python visualize_patrol.py
```

常用参数：

```bash
# 开启底盘小陀螺（3 rad/s）——直观看到大 Yaw 反向补偿、视轴世界角仍匀速
... visualize_patrol.py --chassis-spin 3.0
# 变速小陀螺（ROTOR_VARIABLE）：5..11 rad/s 随机目标、半余弦过渡；窗口内按 X 开关
... visualize_patrol.py --variable-rotor --rotor-seed 1
# 纯理想参考回放（不走物理解算，仅按固件参考摆放关节）
... visualize_patrol.py --mode kinematic
# 启动即打开双 Yaw 惯性耦合前馈 / 固件 -25°/+35° 机械 PitchLimit
... visualize_patrol.py --coupling-ff --pitch-limit
# 自定义巡逻参数（默认全部取自 sentry.yaml）
... visualize_patrol.py --big-yaw-period 4 --small-yaw-amp-deg 35 --small-yaw-period 1.5 \
                       --pitch-amp-deg 20 --pitch-period 1.15 --pitch-turn-fraction 0.2
```

窗口快捷键：

| 键 | 功能 |
| --- | --- |
| `P` / `空格` | 暂停 / 继续 |
| `R` | 重置到展开常态并重新初始化巡逻相位 |
| `W` / `A` / `S` / `D` | 世界系平移：W=+X、S=−X、A=+Y（左）、D=−Y（右）；按住走、松手停 |
| `Q` | 切换冲刺速度（基础 1.5 → 冲刺 3.0 m/s） |
| `O` | 循环切换底盘定速小陀螺（0 / 3 / 6 / −4 rad/s） |
| `F` | 冻结 / 恢复云台巡逻（隔离平移速度跟踪用） |
| `X` | 开关变速小陀螺 `ROTOR_VARIABLE`（5–11 rad/s 随机目标、半余弦过渡） |
| `M` | 切换 物理闭环(SMC+PID) ↔ 理想参考回放 |
| `C` | 开关双 Yaw 惯性耦合前馈 |
| `L` | 开关固件机械 PitchLimit（−25°/+35°）裁剪 |
| `T` | 开关三维扫掠轨迹拖尾 |
| `H` | 折叠 / 展开左侧状态面板（也可点击左上角标题） |
| `G` | 折叠 / 展开右侧波形面板（也可点击右上角标题） |
| `Esc` | 关闭窗口并保存 CSV |
| `V` | 切换相机（等轴 / 俯视 Yaw / 侧视 Pitch / 跟随大 Yaw 系） |
| `,` / `.` | 降低 / 提高时间倍率 |

### 底盘平移 / 移动性能测试（WASD）

模型不再把底盘焊死在世界上：`chassis_turntable` 使用六自由度 `freejoint`，四个轮子由
±4.93 N·m 力矩电机驱动；`chassis_motion.py` 逐行移植 Omni 的速度/角速度/轮速环、力分配
与 M3508 限幅，并在四个轮心施加解析轮地接触（法向弹簧阻尼 + 各向异性摩擦，模拟全向轮滚子）。
因此可以测出真实的加速饱和、轮速饱和、滑移、车体 roll/pitch 与云台耦合误差。

```bash
# 手动驾驶 + 记录 CSV（退出窗口时打印摘要）
... visualize_patrol.py --variable-rotor --csv renders/move_manual.csv

# 可复现剖面：阶跃 / 方形 / 圆形 / 正弦；结束输出 CSV + 指标摘要
... visualize_patrol.py --move-profile step --move-speed 1.5 --variable-rotor \
    --csv renders/move_step.csv

# 圆形剖面 + 离屏视频（相机跟随底盘，顶视）
... visualize_patrol.py --move-profile circle --duration 8 --camera top \
    --render-video renders/move_circle.mp4 --csv renders/move_circle.csv
```

指标：世界系指令 vs 实测 vx/vy、速度误差、四轮滑移率、车体 roll/pitch、云台世界指向误差、
转子过渡状态、轮力矩/功率与力/力矩/轮速饱和。左侧状态面板与右侧 6 组实时曲线同步更新；CSV 列见
`MovementRecorder.COLUMNS`。

可调参数：`--move-speed`、`--sprint-speed`、`--move-accel`、`--move-decel`、
`--pid-wheel-p`、`--pid-velocity-p`、`--pid-omega-p`、`--mu-long`、`--mu-lat`、
`--contact-k`、`--contact-c`、`--no-follow-cam`。

**包络（CAD 几何，按 Q15-b）**：轮半径 0.06298 m、轮心距 0.2419 m、质量 17.75 kg；
轮速上限 52 rad/s → 最大平移 3.27 m/s、最大自转 13.5 rad/s。平移与自转共用轮速预算，
`1.5 m/s + 11 rad/s` 或 `3.0 m/s + 8.8 rad/s` 会触及轮速/力矩饱和；HUD 的
CSV 的饱和列会标出。`sentry.yaml` 的 0.075/0.245/28 kg 是实车参数；
交互输入在 Linux/X11（包括 XWayland）下通过独立 X11 连接读取真实按键状态，
不依赖 MuJoCo 的仅按下回调。松手立即撤销该方向请求，底盘按 `--move-decel`
（默认 8 m/s²）减速；不是瞬间清零物理速度。相反方向互相抵消，斜向速度归一化。
窗口失焦、暂停或重置时取消移动；仍按住的方向键需先松开再按，才会恢复移动。
无可用 X11 显示连接时会报告原因，不再退回“按一下持续走”的行为。

左右面板默认收起，给模型完整视野。点击左上角 `Status [H]` 或按 H 展开状态，
点击右上角 `Waveforms [G]` 或按 G 展开波形；再次操作即可折叠。
面板展开时占用独立区域，三维模型在中间区域显示，不会被信息覆盖。

右侧保留六组波形：Yaw 角速度、云台角度、底盘转速、世界系平移速度、
倾角/四轮滑移率、云台三轴跟踪误差。点击每组 `[+]` / `[-]` 标题可独立展开或折叠，
内容超出高度时在右侧滚轮滚动；默认展开速度跟踪与云台误差。
曲线底部的细标记表示变速小陀螺过渡区间。三维区域中的滚轮控制缩放，左键拖动旋转，
右键拖动平移，Shift 切换对应的水平操作。V 恢复或切换预设视角。
状态面板显示按键请求、平滑后的控制指令、实测速度、误差、倾角与功率。
窗口最小尺寸为 960×640；推荐 1440×900，折叠面板后模型自动获得释放的区域。

回归验证：

```bash
DISPLAY=:1 /home/wanqiq/.local/bin/mujoco-python test_held_keys.py
DISPLAY=:1 /home/wanqiq/.local/bin/mujoco-python test_interactive_input.py
DISPLAY=:1 /home/wanqiq/.local/bin/mujoco-python test_viewer_liveness.py
DISPLAY=:1 /home/wanqiq/.local/bin/mujoco-python test_docked_viewer.py
```

`test_held_keys.py` 会短暂创建测试窗口、切换焦点并合成 WASD 按下/松开事件；
运行前请松开 WASD。`DISPLAY` 应使用当前桌面的实际值。

若要与实车数值对照，按比例折算或改回 `ChassisMotionParam`。

**当前基线**（固件增益：轮速环 P=1、速度环 P=14、yaw 环 P=30；CAD 几何；μ_long=0.9）：
1.0 m/s 阶跃的稳态实测约 0.83 m/s（约 17% 稳态误差），四轮负载不均会让轮速正解算产生
虚假 yaw 速率、使 yaw 力矩环接近饱和；车体 roll/pitch < 1°。这是控制律/摩擦参数的真实结果，
不是数值失稳；可用上面的 PID/摩擦参数覆盖后复测。

### 离线视频 / 截图

```bash
# MP4（可换 --camera iso|top|side|big_yaw）
... visualize_patrol.py --chassis-spin 3.0 --duration 6 --camera top \
    --render-video renders/patrol_top.mp4

# 关键帧 PNG
... visualize_patrol.py --duration 4.2 --camera iso --snapshot-dir renders/snapshots
```

## 界面说明

三维视图中叠加：

- **地面世界罗盘环**：固定世界系参考（红色刻度 = +X 前方）。
- **青色箭头**：大 Yaw 世界航向 `β`。
- **琥珀色扇区**：小 Yaw 相对大 Yaw 的 ±35° 机械摆幅走廊，锚定在真实的
  57.82 mm 偏置小 Yaw 轴上，随大 Yaw 一起转动。
- **激光束**：`muzzle_tip` 沿小 Pitch +X 的实际视轴（绿=正向 `+Vs` 段，橙=反向 `−Vs` 段）。
- **白色细线**：理想参考视轴（目标世界 yaw/pitch），用于对比跟踪误差。
- **彩色拖尾**：视轴末端的三维扫掠轨迹（绿/橙按巡逻相位着色），俯视时呈现对称的
  世界系等速扫掠弧线。

右上 HUD：控制模式、巡逻相位、大/小 Yaw 世界速率、小 Yaw 相对角、世界 Pitch、
三轴跟踪误差、三轴力矩、耦合前馈候选值、PitchLimit 状态，以及小陀螺当前转速与
FIXED / VARIABLE 模式；并新增平移指令/实测、速度误差、四轮滑移、车体 roll/pitch、
转子过渡、功率与 Fsat/Tsat/Wsat 饱和标记。右侧五张实时曲线自上而下为：
世界 Yaw 速率（小 Yaw 实测 vs ±Vs 参考 vs 大 Yaw Vb）、相对角/世界 Pitch（实测 vs 参考）、
底盘角速度（实测 vs 指令，变速小陀螺时可直接看到随机目标与半余弦过渡）、
平移速度（指令 vs 实测 vx/vy）、车体倾角与四轮滑移。

## 物理模型（CAD 保真）

`build_mjcf.py` 从 `360_asm.urdf` 逐 link 提取 `inertial`（质量、质心、完整 3×3 惯性张量，
经 `fullinertia` 保留非对角项）与关节轴/原点，视觉用 `meshes/folding/` 的离线简化网格
（~10 万三角形，包围盒与原 CAD 差 <1.5 mm；`--full-mesh` 用原始 64 万三角形）。

关键几何/物理量已与 `docs/yaw-disturbance/cad-model.md` 交叉验证：

| 量 | MuJoCo 实测 | CAD 推导 |
| --- | ---: | ---: |
| 小 Yaw 有效惯量（展开常态） | 0.020844 kg·m²（含 armature 0.001） | Js = 0.0198439 |
| 双 Yaw 耦合 `C_α(0)` | 0.0045763 kg·m² | a·hx = 0.0045763 |
| Pitch 重力矩（水平位） | 0.9786 N·m | m·g·cx = 0.9786 |

装配关系（与 `FOLDING_TEST.md` / `model.sdf` 一致）：

- `360_base` 绕 Z 转 −45°，使 CAD 的 +X/+Y 对角对齐导航 +X；
- 展开常态：大 Yaw `360_ref_ref1_frame` = +π/4，小 Yaw = 0，
  `yaw_joint2/3/4` = −1.6（`yaw_joint3/4` 用 MuJoCo `equality` 原生 mimic 约束联动），
  `yaw_joint5` = +1.6（炮管水平）；
- 底盘是六自由度 `freejoint`：Omni 力矩控制驱动平移与自转，四个轮心由解析轮地接触
  （法向弹簧阻尼 + 各向异性摩擦）提供支撑与牵引；地板/轮子仍不生成 MuJoCo 几何接触
  （`contype/conaffinity=0`），由 `chassis_motion.py` 施加。

> 说明：底盘现在支持真实的全向平移与 roll/pitch（不再只是原地自转）。多体动力学、重力、
> 双 Yaw 偏置惯性耦合、mimic 联动均真实生效；轮地力为解析模型，非原生接触。

## 巡逻算法（移植自 `Gimbal.hpp`）

平面推导见 `docs/gimbal-world-patrol-plan.md`。令 `Vb = 2π/Tb`，`J = 4A/T`：

```
Vs = (J + sqrt(J² + 4Vb²)) / 2
t_forward  = 2A / (Vs − Vb)
t_backward = 2A / (Vs + Vb)
```

`sentry.yaml` 首版参数（`Tb=4s, A=35°, T=1.5s`）下：

```
Vb = +90.000 °/s,  Vs = ±148.046 °/s
关节顺摆 +58.046 °/s、逆摆 −238.046 °/s
t_forward = 1.205939 s, t_backward = 0.294061 s  (和 = 1.5 s)
```

即**世界系视轴正反扫速大小相同**，小 Yaw 关节在机械端点瞬时换向（无提前减速）。

### Pitch 圆角三角波（`EvaluatePatrolPitch`）

Pitch 不再用正弦，而是在 ±A（A=20°）之间做**梯形速度**规划：每四分之一周期
`quarter = Tp/4` 中，两端各 `blend = turn_fraction·quarter`（默认 0.2）用于抛物线换向，
中间 80% 为匀速巡航：

```
cruise_rate = A / (quarter − 0.5·blend)      # Tp=1.15 s 时约 77.29 °/s
turn_accel  = cruise_rate / blend            # 约 23.46 rad/s²
```

解析位置/速度/加速度同时送入 LQR-ESO 与 legacy Pitch 串级 PID 的参考前馈。
与旧正弦相比，Pitch 在中央仰角带的扫掠速率稳定，不会在 0° 冲快、在 ±20° 停留。

**周期解耦**：`pitch_period_s = 1.15` 与小 Yaw `1.5 s` 的比值为 30:23、与大 Yaw
`4.0 s` 为 80:23，均互质；三轴不再 1:1 锁相，因此小 Yaw 每次经过同一方位角时
Pitch 高度不同，避免形成固定的探测盲区。

### 变速小陀螺（`VariableRotorProfile`）

`ROTOR_VARIABLE` 不是定速旋转，而是同向随机变速：在 `[omega_min, omega_max]`
（默认 5–11 rad/s）内随机选取下一个目标，相邻目标至少跳变 `min_step`（2.5 rad/s），
到达后随机驻留 `dwell_min..dwell_max`（0.25–0.85 s），过渡段用半余弦
`0.5·(1−cos(πu))` 保证起止角加速度为零，峰值角加速度不超过 `max_accel`
（8 rad/s²）。xorshift32 种子固定时结果完全可复现；`direction < 0` 表示负向旋转。
仿真的底盘转台与四轮角速度都跟随该时变转速。

移植的代码：`WorldFramePatrolPlanner`（规划器，含 `evaluate_patrol_pitch`）、`YawSmc`（FTSMC 滑模，
与 `YawSmc.hpp` 逐行一致）、`LibXrPid`（Pitch 串级 PID）、`YawDisturbanceEstimator`
（偏置轴惯性耦合前馈）、`VariableRotorProfile`（变速小陀螺，与 `Omni.hpp` 逐行一致）。

## 控制器参数来源（重要）

`sentry.yaml` 中部分轴仍是**占位值**（大 Yaw `c=k=ε=0`、`j_yaw=0`；`pid_pit_*` 的 `p=1.0`；
`pit_lc=0.6`）。为得到稳定的动态可视化，`patrol_controller.py`：

- **小 Yaw**：使用 `sentry.yaml` 的真实整定增益（`c=16.572, k=7.632, ε=6.575, sat=0.058`）
  与真实力矩上限 `2.223 N·m`、惯量 `j_syaw=0.03953`——**与量产一致**；
- **大 Yaw**：用 CAD 真实展开惯量 `0.1731 kg·m²` + 一套阻尼良好的 `YawSmc` 增益；
- **Pitch**：用 CAD 真实惯量 `0.01609` + 由 CAD 计算的精确重力补偿项 `m·g·(cx·cosθ − cz·sinθ)`
  + 平滑跟踪 PID；机械限位 `[-25°, +35°]`（`-0.43633 / +0.61087 rad`）与 `sentry.yaml` 一致，
  默认关闭裁剪以便观察完整 ±20°，按 `L` 或 `--pitch-limit` 打开。
- **变速小陀螺**：几何（`wheel_radius=0.075 m`、`wheel_to_center=0.245 m`）与
  `variable_rotor_*` 参数全部取自 `sentry.yaml`；`max_yaw_rate` 按固件
  `wheel_radius·OMNI_MOTOR_MAX_OMEGA / wheel_to_center`（52 rad/s 轮速上限）推导。

这些都是**仿真可视化用参数，非实车标定**，不代表已完成控制增益整定或实机验收。

## 自检

```bash
/home/wanqiq/.local/bin/mujoco-python test_patrol_sim.py
```

覆盖：`sentry.yaml` 参数解析（含 1.15 s Pitch 周期、`pitch_turn_fraction`、30:23 / 80:23
互质关系、−25°/+35° 机械限位）、Python `YawSmc` 与编译版 C++ 的逐点比对（最大误差 ~1e-6 N·m）、
巡逻运动学不变量（±Vs、前后段时间）、圆角三角波不变量（80% 匀速占比、换向角加速度、关键相位
解析值）、MuJoCo 动态闭环在底盘 0 / ±4 rad/s 定速小陀螺下的跟踪（大 Yaw +90°/s 误差 0.1°、
Pitch ±20° 误差 0.2°、mimic 误差 ~1e-5 rad）、机械 PitchLimit 不裁剪 ±20° 扫掠、耦合前馈生效、
`VariableRotorProfile`（幅值/方向/最小跳变/驻留/峰值角加速度/种子可复现）以及变速小陀螺下的
MuJoCo 闭环跟踪。当前全部 PASS。

## 已知差异 / 边界

- 轮地为解析四点接触（非 MuJoCo 原生碰撞）；已支持有限宽度的分段平面坡台；未建模滚子几何、台阶竖直面与更细粒度的接触。
- 几何/质量采用 CAD 值（0.06298 m / 0.2419 m / 17.75 kg），与 `sentry.yaml` 的
  0.075 m / 0.245 m / 28 kg 不同；因此绝对加速度与轮速包络与实车有约 19% 差异
  （见上文“包络”说明）。
- 未建模 MID360 点云、Point-LIO、导航栈；本工具展示云台巡逻、底盘运动及坡度补偿动力学。
- Pitch 编码器零位映射与实车不一致（固件 `pit_zero=0.8` 为占位）；可视化按 CAD 展开几何处理。
- 大/小 Yaw 控制器整定仅用于可视化，实车增益与限位仍需按 `sentry.yaml` 标定。


## 坡面与上坡补偿可视化

保持现有启动方式（默认启用补偿）：

```bash
cd /home/wanqiq/Mujoco
/home/wanqiq/.local/bin/mujoco-python visualize_patrol.py --variable-rotor --csv renders/move_manual.csv
```

原出生点和地面保留，沿世界 +X 方向新增坡台：

| 区域 | 世界 X 范围 | 坡度 | 宽度 |
| --- | --- | --- | --- |
| 缓坡 | 1.5–3.5 m | 3° | 3 m（Y=±1.5 m） |
| 主坡 | 3.5–6.5 m | 12° | 3 m |
| 顶部平台 | 6.5–8.5 m | 0° | 3 m |

使用原有 WASD 按住移动驶上坡台；按键对应世界方向沿用现有约定，+X 为 W。
按 **B** 开关补偿，按 **H** 展开状态面板，在面板内滚轮查看新增数值。
**X** 切换变速小陀螺，**O** 选择定速小陀螺。坡面和出生点不随开关改变。

箭头图例：红色是重力沿底盘平面的分量，青色是启用增益后的补偿合力，金色是各轮分配的补偿地面驱动力，绿色是车头方向。
重力、合力及轮力使用共同的 0.02 m/N 长度比例；零力不绘制箭头。金色箭头和面板中的轮端补偿力矩都表示限幅前需求，最终轮力矩包含原有闭环及其他控制项。

计算沿用当前固件 `tools/vendor/Chassis/Omni.hpp` 的重力投影和平滑启用算法：由实际底盘姿态求 `up_body = R_WB.T @ [0,0,1]`，
`u = clamp(norm(up_body.xy)/sin(pi/50), 0, 1)`，`gain = u*u*(3-2*u)`，
`F_body = mass*9.81*gain*up_body.xy`。补偿力以零附加偏航力矩分配四轮。
质量和轮几何保留现有 CAD 参数，不直接使用固件的 28 kg。CAD 轮关节正转方向与驱动方向相反，补偿电机力矩为负的轮力乘半径；测试通过虚功关系核对该符号。

面板显示实际倾角、平滑增益、前向/左向补偿力、RF/LF/LB/RB 补偿力矩；CSV 新增相应字段、补偿开关、位置和模型质量/轮半径，原有 `tau_*_nm` 保留最终总轮端输出。CSV 在正常关闭窗口后保存。

地面接触采用与可视坡台共用的 `slope_terrain.py` 分段平面和每轮局部法向，仍使用解析四点弹簧阻尼与各向异性摩擦，非 MuJoCo 原生碰撞。
平台侧面及末端没有竖直墙碰撞；驶离边缘会落向原平地。动力学仅用于此模型的演示，不能用作实机补偿效果验收。

验证：

```bash
/home/wanqiq/.local/bin/mujoco-python test_uphill.py
/home/wanqiq/.local/bin/mujoco-python test_patrol_sim.py
```

`test_uphill.py` 从原出生点实际驶入坡面、越过接缝后停驶并自转；检查重力投影、平滑增益、360°朝向下的方向、轮力矩虚功、地形连续性和运动稳定性，输出 `renders/uphill_validation.csv`。
设计确认记录见 `docs/uphill-compensation-visualization.md`。


### 坡面下滑修复（2026-12-09）

解析接触力现随每个最大 0.1 ms 的物理子步刷新；控制器、输入整形和巡逻规划继续为 1 kHz。
接触点速度按 MuJoCo 根部子树质心换算。交互和离屏渲染共用 `GroundContactModel.advance()`，避免两种入口采用不同的积分方式。

为维持交互性能，四轮接触的固定算术由 `contact_kernel.cpp` 加速，首次运行自动使用系统 `c++` 编译到 `.cache/contact/`，后续按源码哈希复用。
编译不可用时会提示并使用 Python 后备实现，数值模型一致，运行较慢。

新增回归覆盖 13° 坡面上的定速与变速小陀螺：10 s 净下移约 2.25 / 2.33 cm，拟合漂移约 2.31 / 2.48 mm/s。
这是重力补偿及现有轮速闭环的表现，仍有少量残余漂移；未增加位置保持控制。
诊断命令与修复记录见 `diagnostics/slope-drift.md`。
