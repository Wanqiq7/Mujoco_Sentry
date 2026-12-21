# Pitch 神经网络训练与软件验收

这是独立的 Python 工程。核心命令只读取本包、显式机器人素材及本包安装的依赖。导航、ROS、地图、雷达、根目录 CMake/构建缓存和固件均不是核心依赖。

当前实现学习完整 Pitch 力矩：FP32 `8→32→32→1`、ReLU、1 ms 物理步长与策略周期、固定物理归一化、`2*clamp(mu,-1,1)` N·m。网络之后没有 PID、重力/惯性前馈、滤波或硬变化率限制。提交命令、执行延迟及协议量化后的施加力矩分别记录。产品默认继续使用原控制器，尚无模型被采用。

## 环境与素材

在工程根目录运行：

```sh
uv sync --project training --locked
uv run --project training --locked sentry-pitch --help
uv run --project training --locked sentry-pitch preflight --robot-assets "$PWD/assets"
```

`uv.lock` 固定 mjlab 提交 `447b0edb93844cc6ea25ff1a0aab8dd8ee173730`、MuJoCo core/Warp 4.0.1、Torch 2.14.0 和 RSL-RL 5.5.2 等依赖。首次安装需联网下载锁定依赖。训练、GPU rollout 和 Warp 对照需要可用的 NVIDIA CUDA 环境；帮助、原生 CPU 评估和导出不要求 GPU。C++ 集成另需 CMake ≥3.22、Ninja、C/C++ 编译器；ARM 构建使用固件自己的工具链。

默认素材位置由 `config/pitch/pitch_robot.yaml` 相对路径解析，也可用 `--robot-assets` 指向只有以下文件的独立目录：

- `scene-template.xml`
- `cad/360_asm.urdf` 及模板引用的 `cad/meshes/`
- 对应来源和许可文件

生成器直接从公共 MJCF 获取质量、惯量、网格及关节，不调用导航生成器。固定底座、两个 Yaw 及折叠机构，仅 Pitch 活动。所有生成文件写入本包输出目录。模型预检核对展开构型、符号、零位、重力、有效惯量与固定轴残余运动。`cad-unfolded-v1` 是仿真校准，`hardware_verified: false`；它不代表已完成机械标定。

建议使用上面的 editable 环境。如果单独安装 wheel，需显式设置 `SENTRY_PITCH_WORKSPACE=/absolute/path/to/training` 并提供 `--robot-assets`，防止输出写入 site-packages。

## Pitch 策略 viewer

`play` 在独立训练工程中打开 MuJoCo 3D 窗口，加载明确指定的 checkpoint 并实时运行确定性 Actor。它复用 CPU 验收的固定底座模型、1 ms 物理步长、八维观测、参考轨迹、随机化、延迟和力矩提交逻辑，不加载导航或固件。批量 PPO 训练仍无窗口；查看已有检查点不会更新权重，也不会将其自动标记为通过验收。

```sh
# 在工程根目录运行，指定已训练的模型文件。
CHECKPOINT="${CHECKPOINT:?请先设置 CHECKPOINT 为模型文件路径}"

# Pitch 连续跟踪，完成后重复；需要桌面 DISPLAY / OpenGL。
uv run --project training --locked sentry-pitch play \
  --checkpoint "$CHECKPOINT" --case sine --loop

# 定点保持、往返，或者重现完整随机化中的具体用例。
uv run --project training --locked sentry-pitch play --checkpoint "$CHECKPOINT" --case hold_10
uv run --project training --locked sentry-pitch play --checkpoint "$CHECKPOINT" --case sweep
uv run --project training --locked sentry-pitch play --checkpoint "$CHECKPOINT" --case random_056 --paused

# 相同逐拍执行路径的无窗口检查；不需要 CUDA / DISPLAY。
CUDA_VISIBLE_DEVICES='' uv run --project training --locked sentry-pitch play \
  --checkpoint "$CHECKPOINT" --case sine --duration 2 --headless
```

窗口显示参考角和实际角、提交和施加力矩的曲线，以及瞬时误差、策略摘要和运行状态。青色箭头表示参考 Pitch，金色表示实际 Pitch。两根箭头上下错开以避免遮挡，比较方向即可。文字和箭头对应当前仿真时刻，力矩显示最近一次提交和施加的值。曲线与 CSV 沿用 CPU 评估的步前采样时刻。

控制键为 `P` 暂停/继续、`N` 单步 1 ms、`R` 重置同一种子用例、`[` / `]` 调速、`F` 恢复 Pitch 近景、`Q` 退出；鼠标旋转/平移/缩放。GUI 使用物理状态的独立副本，窗口中的拖拽或内置控件不向策略物理模型施加外力。

默认每回合 10 仿真秒、1 倍速、窗口 60 FPS；`--duration`、`--rate 0.125..8`、`--fps 1..120` 只改变查看方式，物理和策略步长始终是 1 ms。`--case` 使用固定验收用例名：`hold_-24` 到 `hold_34` 的已配置保持点、`sweep`、`sine`、`reversal`、`random_000..099`、`corner_0..7`。正常完成可用 `--loop` 重复；物理保护触发后暂停并显示原因，必须显式重置，不自动继续。

请使用当前训练工作区内的可信检查点 `training/output/pitch/<run_id>/mjlab/model_*.pt`，同一运行目录下需保留 `pitch_run.json`。播放拒绝外部运行目录及符号链接形式的 `play/`。每次播放写入 `training/output/pitch/<run_id>/play/<play_id>/`，保存模型、校准、策略摘要、每回合 CSV 和指标以及 `pitch_play.json`。交互模式另存按键记录 `controls.json`。播放始终标记为 `policy_visualization`、`formal_acceptance=false`；它不替代 CPU/C++ 正式验收。`--headless` 不允许 `--paused` 或 `--loop`，避免无窗口进程等待键盘。

## 训练、评估与导出

```sh
# 不训练的短 GPU rollout
uv run --project training --locked sentry-pitch smoke --num-envs 4 --steps 128

# 小预算端到端训练
uv run --project training --locked sentry-pitch train --num-envs 32 --iterations 12

# 标称训练；标准预算在配置中
uv run --project training --locked sentry-pitch train \
  --train-config training/config/pitch/pitch_train_nominal.yaml --seed 1

# 显式选择上次日志输出的具体文件，禁止隐式 latest
CHECKPOINT=/absolute/path/to/training/output/pitch/RUN_ID/mjlab/model_599.pt

# 恢复优化器、Actor、Critic；新运行、新种子物理回合，记录父检查点
uv run --project training --locked sentry-pitch train \
  --train-config training/config/pitch/pitch_train_robust.yaml \
  --num-envs 128 --iterations 1400 --resume-checkpoint "$CHECKPOINT"

# 独立验收：9 个保持、3 条连续轨迹、100 个随机回合、8 个组合压力用例
CUDA_VISIBLE_DEVICES='' uv run --project training --locked sentry-pitch evaluate \
  --checkpoint "$CHECKPOINT"

# 同起点/PVA 的确定性闭环，以及短期开环动力学对照
uv run --project training --locked sentry-pitch compare-policy --checkpoint "$CHECKPOINT"
uv run --project training --locked sentry-pitch compare-dynamics

# 原始八维物理观测 → 归一化 → Actor → clamp → N·m 的完整导出
CUDA_VISIBLE_DEVICES='' uv run --project training --locked sentry-pitch export \
  --checkpoint "$CHECKPOINT"
```

训练配置记录阶段边界：邻域保持、全区间保持、连续轨迹、物理随机化、传感/执行链随机化。阶段在回合重置时应用；恢复训练的第一个回合直接采用对应阶段。`iterations` 指本次新增的更新数，不是恢复后的总迭代号。Actor 与 Critic 均只观察约定八维，不用隐藏物理参数。初始训练种子建议分别使用 1、2、3；独立验收使用固定的另一组种子。

输出固定在 `training/output/pitch/<run_id>/`，每次运行、评估及导出独占新目录。`pitch_run.json`、配置快照、输入 SHA256、版本、训练时间/转移数及精确检查点保存于其中；新运行还保存源码快照。旧的首次验证运行只含当时的源码摘要，报告会注明区别。模型、CPU CSV、C++ CSV、TensorBoard 日志和构建目录不会写到导航目录。

`evaluate --smoke` 仅运行两条用例；无论分数多好，都不能用于采用。报告中的 `passed` 是物理门限结果；命令能够执行完成不表示策略达到指标。失败回合保留失败原因与已有轨迹。保持统计从参考片段结束后固定等待 1 秒开始，连续轨迹从固定 1 秒开始，启动段另外报告。

导出包含 `pitch_policy.json`、C++ 权重/接口头、完整 N·m ONNX、1024 组逐层数值向量及带文件摘要的 manifest。导出不会修改固件，也不会把任何模型自动标为已采用。

## 独立正式固件验收

```sh
POLICY=/absolute/path/to/training/output/pitch/RUN_ID/export/EXPORT_ID/pitch_policy.json
uv run --project training --locked sentry-pitch validate-cpp \
  --policy "$POLICY" --firmware-root /absolute/path/to/firmware
```

此入口使用 `integrations/firmware/CMakeLists.txt`，构建目录在 `training/build/`。它编译指定固件的实际 `Gimbal.hpp`、`SolveLegacyPitch`、`PitchNeural`、CMD、Motor、DMMotor、RMMotor 和 LibXR。PID 与 NN 使用同一 PVA、输入噪声、传感年龄、协议量化、执行延迟、力矩上限和本包原生 MuJoCo plant。没有 Python PID 或另一份 C++ 控制器。

`PITCH_NEURAL_HOST_VALIDATION` 仅提供窄 PVA 注入与正式 PID 选择，不改变产品控制入口。候选权重使用显式绝对头文件宏，启动时核对内置摘要，避免误验旧模型。另编译无模型程序验证启动拒绝。协议编码直接调用固件 DM4310 codec：位置 ±2π、速度 ±30、力矩 ±10 N·m，分别为 16/12/12 位。

缺少固件时只影响该命令。`validate-simulator --sim-executable /explicit/program --run /explicit/run -- ...` 是可选导航联调，默认不调用导航或 ROS；所选程序需能在 60 秒内结束。核心流程不依赖这个命令。

## 采用门禁与产品入口

```sh
uv run --project training --locked sentry-pitch adopt \
  --policy "$POLICY" --firmware-root /absolute/path/to/firmware \
  --cpu-report /absolute/path/to/pitch_metrics.json \
  --cpp-report /absolute/path/to/pitch_cpp_metrics.json \
  --dynamics-report /absolute/path/to/pitch_policy_comparison.json \
  --arm-report /absolute/path/to/pitch_arm_build.json
```

默认只检查，明确加 `--apply` 才复制。门禁要求相同策略摘要、完整独立用例、固定指标、C++ 边界/逐层数值、确定性 Warp/CPU 闭环、匹配控制源码和 sentry 配置的完整 ARM ELF 及导出文件摘要全部通过；目标固件目录也必须与这些源码和配置摘要相同。smoke、纯推理 ARM probe 和不匹配的旧报告会被拒绝。采用文件是普通独立文件，不链接 `training/output/`；已有采用模型不会被自动覆盖。

固件命令为 `gimbal_nn status`、`start hold <joint_deg>`、`start sweep`、`abort`、`ack`、`release`、`selftest`。默认没有权重，且产品 `calibration_confirmed=false`，因此不能误启台架。退出/故障保持旋转轴及 fold 卸力联锁，须显式 release；故障不能自动回退 PID。板端部署方案见 `../firmware/docs/gimbal-pitch-neural-deployment.md`。本次软件实施不含烧录或真实电机运动。

## 开发验证与清理

```sh
uv run --project training --locked pytest training/tests -q
uv run --project training --locked mypy --config-file training/pyproject.toml training/src/sentry_pitch
uv run --project training --locked ruff check --config training/pyproject.toml training/src training/tests
uv build --project training

# 只删除一个本包拥有的运行；拒绝外部路径
uv run --project training --locked sentry-pitch clean --run /absolute/path/to/training/output/pitch/RUN_ID
```

训练输出和 `training/build/` 均独立归属。导航清理不处理本包。隔离验证在临时副本执行，不删除工作区。
