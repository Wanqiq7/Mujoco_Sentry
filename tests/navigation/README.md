# Navigation migration checks

## Navigation scenarios

Use RMUC 2026 for navigation and avoidance when possible. Build custom scenes in this project. Keep the full CAD model, wheel contacts, firmware, sensors and production navigation on the robot under test. Traffic can be a virtual obstacle with lidar returns and contacts. Keep the retired planar bench out of navigation tests.

Use `--scene rmuc-2026 --phase full --lidar` to include the tunnel coordinator. It reads the Point-LIO chassis speed and looks up `map → base_link` through GICP and Point-LIO. The `navigation` phase omits tunnel handoff. Keep simulator truth for recording, replay and scoring only. Use a point-cloud map and GICP in custom worlds as well.

With no scene specified, navigation and full use RMUC 2026. Flat and template
lack GICP landmarks and support bridge or LIO only. Simple, simple-tunnel and
slalom navigation generate a reference PCD from static scene boxes and ramp
dimensions. The two simple courses have elevated wall features to distinguish
opposite sides. Slalom uses the navigation phase. GICP supplies
`pcd_map → camera_init` after convergence, with a static `map → pcd_map`.
There is no fallback to simulator pose.

Both raw frames `mid360` and `mid360_imu` coincide with `body` in simulation.
Point-LIO consumes `/sim/gimbal/joint_states` and publishes the three URDF
joints from `lidar_yaw_mount` through `yaw_link1` and `yaw_link4` to
`small_pitch`. The `vision_gimbal` alias shares its mechanical origin.

### RMUC traffic

After building and installing the simulator and the navigation workspace, run one scenario at a time on a spare local ROS domain. Set `NAVIGATION_PREFIX` to the selected workspace's install directory if needed.

```bash
out=$(mktemp -d)
ROS_DOMAIN_ID=84 tests/navigation/rmuc_traffic.bash moving "$out"
ROS_DOMAIN_ID=84 tests/navigation/rmuc_traffic.bash park "$out"
ROS_DOMAIN_ID=84 tests/navigation/rmuc_traffic.bash empty "$out"
```

The driver sends one map goal (9.55, 5.45) after 11 s when the executor is active. A virtual red car uses a force-limited slide actuator starting at 11.8 s. It crosses 1.8 m in 12 s or enters 0.9 m in 1.2 s and stays. These are reference motions. Use `poses.csv` and the recorded model to measure the actual motion. The car runs no firmware, localization or planner. Its timing is independent of the robot's pose and the planner receives no traffic coordinates.

The fixture declares the left half before the match for GICP cold start. It streams the original 2,400 MID360 rays per 10 ms acquisition and uses the existing `mujoco_flat_v1` dynamic guard profile with the 0.321 m circular footprint. This exercise on the RMUC surface is not a braking calibration for slopes or hardware. The driver exits successfully only when the simulator exits cleanly and navigation reports success. Use `events.log` for timing and `contacts-*.tsv` for collision checks.

### RMUC four-car encounters (02:26–03:20)

Run from this checkout after `./build.bash`, with ROS 2 Jazzy, the navigation installation and the CUDA Warp lidar environment used by the traffic tests. Use a free local ROS domain (default 84). Run one command at a time.

```bash
tests/navigation/rmuc_convoy.bash all          # 1–8, headless, one continuous session
tests/navigation/rmuc_convoy.bash sw           # 1–2, independent southwest start
tests/navigation/rmuc_convoy.bash ne --gui     # 5–6, MuJoCo and RViz
tests/navigation/rmuc_convoy.bash nw           # 7–8, independent northwest start
```

All four modes accept `--gui`, `--rate 0.75` (simulation time per wall second) and `--output DIR` (parent of a new run directory). The full mission ends after the first failed goal or timeout. It continues through contact so the log can show whether the robot eventually arrived. A failed test exits with status 1. Do not add the independent scores to the continuous result.

| Goals | Estimated map targets (x and y in metres, heading in degrees) | Traffic |
| --- | --- | --- |
| 1–2 | (2.55, 5.15, −32), (9.30, 4.57, −30) | Red approaches from the east and blue crosses diagonally on goal 2. |
| 3–4 | (9.90, 0.80, −90), (17.95, 1.48, 0) | Red and blue drive north on goal 3 and wait in the northwest. |
| 5–6 | (24.90, 9.50, 74), (19.90, 9.65, 175) | Cyan approaches from the west at a commanded 1.2 m/s on goal 6. |
| 7–8 | (9.58, 9.63, 165), (3.30, 9.30, 180) | Red and blue drive east on goal 8. |

The video shows measured poses and cuts the middle of the route. All targets are estimates. Goals 3 and 4 use the lower tunnel exits in `tunnel_matrix.py`. Goal 2 is shifted north to clear the local map edge. The final display of (3.25, 9.28, 179°) is a measured pose. The video reports 8/8, no contact and 5.6 cm final error at a 2.0 m/s speed limit. These are comparison values. This fixture retains the traffic profile with MINCO capped at 1.25 m/s and the existing tunnel controller at 1.5 m/s.

All four patrols are present throughout. Orange shuttles independently. The 0.321 m radius bodies in `assets/worlds/rmuc-2026/convoy.xml` approximate the navigation footprint with force-limited slides. They reflect lidar and collide with the primary and each other. They follow a prescribed surface height with fixed heading and no terrain contact or independent firmware. Segment starts place the other patrols at their corresponding staging positions. The driver sends map goals through the navigation panel interface. Only the simulator gets the goal index for starting patrols. GICP cold start uses the declared starting half (east for `ne`). No vehicle coordinates or velocities from the simulator enter the planner.

#### Watching the run

Set `NAVIGATION_PREFIX` to the install directory if different from `~/Sentry/navi_minco_bit_jazzy/install`. GUI mode needs a display, the matching source tree (`NAVIGATION_ROOT`, default parent of the install directory), rsync, patch, CMake and Ninja. It compiles a private copy of `minco_planner` under `build/convoy` on the first run and verifies library resolution. The patch reads the observation and bound velocity query at planning time. A timer samples the latest snapshot. No external source or installation is patched. Headless mode uses the installed library.

RViz follows `base_link`. The orange trail is the localized map trajectory and the existing `/opt_path_vis` display shows the planned path. On `/sentry/convoy/plan`, red and amber boxes show confirmed and tentative tracks. Labels give track ID and estimated speed. Yellow arrows show one second of estimated motion. The colored grid shows the distance penalty sampled from the planner's velocity field. Blue to red corresponds to increasing penalty, saturated at 0.65 m. A stationary or unconfirmed track may have no colored area. Display markers are observations and may have gaps or false positives.

To inspect the latest recorded model for a scenario without running ROS, use a Python environment with MuJoCo 4.1 and a display. The viewer restores the starting pose from `mission.json` and keeps the model stationary. Omit `--overview` for a close view of the primary. Supply `--output DIR` if the runs are stored elsewhere.

```bash
python3 tests/navigation/convoy/view_model.py all --overview
```

#### Scoring and replay

Each run prints a unique directory under `output/convoy`. Start with `summary.json` and `mission.json`. Inspect `events.log` for action feedback, `paths.jsonl` for planned paths, `console.log` for tracking, braking and tunnel decisions, and `audit-result.json` for the external navigation audit. `convoy-*.csv` records simulated XY positions and two contact bit masks at 1 kHz, in red, blue, cyan, orange bit order. Count each tick with primary contact once, including simultaneous contact with multiple cars. Distances are centre-to-centre. Contact requires actual MuJoCo contact with nonpositive distance. Missing or incomplete evidence invalidates a run.

A moving encounter requires a designated patrol within 2 m while its goal is active, with measured speed at least 0.30 m/s and direction cosine at least 0.90 relative to the expected approach. The primary may be yielding. Endpoint error is measured at the last sample after the final success and a one-second dwell. It is absent if the last goal was missed. Passing requires all goals and encounters, zero vehicle contact, complete evidence, a clean exit and an unchanged audit. GUI runs also require trail, box, speed, arrow and field messages.

```bash
python3 tests/navigation/convoy/score.py "$RUN"
python3 tests/navigation/convoy/plot.py "$ALL" "$SW" "$NE" "$NW" --output trajectories.png
python3 -m unittest discover -s tests/navigation/convoy
```

Use actual run directories for the variables. Offline scoring requires NumPy. The optional plot also uses Matplotlib and Pillow.

#### 会车测试术语

**主车**
接受导航目标、在场地中行驶的被测哨兵。

**陪测车**
在场地中按指定路线运动、与主车形成会车情形的车辆。片中所说的“四台同尺寸动态小车”指四台陪测车。
_Avoid_: 目标点、导航目标

**导航目标**
要求主车到达的指定位置和朝向。画面中报告的主车实测位姿与下发的导航目标可能存在偏差。

**跟踪目标**
感知系统根据观测持续关联的物体。受遮挡、漏检或误检影响，跟踪目标数量可能与场内陪测车数量不同。

**连续任务**
主车在同一场地内依次前往八个导航目标，途中连续经历西南、东北和西北三段会车。

**分段复测**
从某一段独立的起始状态出发，单独复现该段会车。各段的独立成绩不能合并为一次连续任务的成绩。

**会车**
主车在指定路段接近按预期方向行驶的陪测车。即使主车停车让行，也可能发生会车。

**车间接触**
两车实体发生接触。多车同时接触主车时，主车的接触总时长只计一次。

**终点误差**
任务结束时主车中心与该任务最后一个导航目标的平面距离。未到达最后一个导航目标时不计终点误差。

## Component checks

Run from the simulator checkout after `./build.bash`. These tests are not runtime dependencies. Each run uses a **new** output path. Use the selected navigation workspace for both `NAVIGATION_ROOT` (source checkout) and `NAVIGATION_PREFIX` (its `install`). The command probe additionally needs the firmware checkout selected by `PLDX_SOURCE_DIR`. It exercises the current MuJoCo command adapter offline against the shared firmware/bridge reference.

```bash
out=$(mktemp -d)
scripts/check-navigation "$out/traces"                  # or --suite motion / --suite expiry
ctest --test-dir build --output-on-failure
python3 tests/navigation/parameters.py "$NAVIGATION_PREFIX" "$RMUC_RUN" "$out/audit.json"
python3 tests/navigation/slalom.py "$NAVIGATION_PREFIX/navi2/share/navi2/maps/slalom"
```

The first command runs two independent processes for each pairing, with 1 ms sampling. `bridge` is a hypothetical evaluation at each tick; `inputs[].delivered` determines whether the receiver actually got a frame. `last_ms` is the last delivery (including invalid frames), not the last valid command. `legacy_input` records the actual simulator delivery flag, three components and reset flag. Capture uses the last `control_state` publication **in that tick**. Velocities are m/s and rad/s, angles radians and ages ms. Self-controls do not invert the result: a mismatch exits nonzero. `differences.json` is written only after all requested traces ran. No acceptance should depend on a fixed count of differences. `--suite expiry` evaluates source and stopped/moving state independently of the initial axis error. `expiry.json` records first divergences plus both 200 ms observations. `--suite all` remains strict on every field.

`RMUC_RUN` must be a newly produced RMUC run with `point-lio.yaml`, `navigation.yaml` and `gicp.yaml`. The audit compares selected installation inputs, not the live ROS parameter service. Its unverified list prevents it being used to authorize a switchover. The static audit never executes a hardware launch file. `--declared-deadzone VALUE` can annotate a matching, explicitly declared experimental MPC value; it never enables an experiment or verifies runtime state.

## ROS probes

Run `python3 tests/navigation/test_tunnel_crossing.py` for the standalone geometry checks.
Run `python3 tests/navigation/test_passage_control.py` for RMUC bidirectional approaches,
steering at full passage speed and bounded traction recovery.
After sourcing Jazzy and the navigation installation, run `python3 tests/navigation/navigation_wait.py`
to exercise pose delivery, action cancellation and passage ownership with a simulated clock.
Neither command starts any nodes.

Use a fresh shell, an unused nonzero `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, no peers or discovery server and no attached hardware graph. Source Jazzy. Run **one** probe at a time:

- Source the navigation installation built with tests and run `python3 tests/navigation/frames.py`. It only invokes the injected `chassis_command_capture` executable, never the device executable.
- Run `python3 tests/navigation/launch_contract.py` to construct 14 real launch variants without starting nodes. It checks phase/world/handover routing, custom executor configuration, the absence of retired server nodes and the supported shared launch arguments.
- For the sensor bridge, instead source a prefix containing only the `livox_ros_driver2` and `ros_interfaces` message packages. Run `python3 tests/navigation/bridge.py dist/sentry/bin/sentry-sim "$MESSAGE_PREFIX" "$out/bridge"`. This checks subscriptions and a complete reset on `--scene slalom --phase bridge`. The native publisher supplies raw joint and mount feedback; this phase starts no posture policy or navigation executor.
- For navigation controls, run `python3 tests/navigation/rviz_goals.py` after building. This checks the installed controller against a test action server and lifecycle service: disconnect, invalid input, rejection, 24 serial replacements, feedback, success, failure and cancellation before acceptance. Simulation time stays paused.
- Build `cmake --build build --target sentry-rviz-check` and run `build/sentry-rviz-check PROFILE.rviz PANEL.png` with a desktop `DISPLAY` and the simulator's `dist/sentry` prepended to `AMENT_PREFIX_PATH`. Use a generated navigation profile. This opens its own RViz test window, checks real coordinate/cancel buttons, map mouse gestures, status expiry/reconnection and configuration reload, and asserts that no Nav2 RViz library is loaded. It saves a panel image. The test publishes synthetic status, so use a separate domain from any running simulation.
- Run `python3 tests/navigation/rog_map_follow.py` with the installed navigation stack and Warp. It drives the default RMUC 2026 start to (9.90, 4.35), checks the latest distance field with a usable transform into `map` every 20 ms, and compares its center to `base_link` in `camera_init`. It requires matching field, grid and occupied timestamps and a moving P95 offset below 0.25 m. It also compares when the simulated chassis and the visible window each move 10 cm from rest, allowing less than 300 ms difference. The probe writes samples and metrics to a fresh output directory. It excludes RViz rendering time.
- Run `python3 tests/navigation/visualization_session.py` with a desktop `DISPLAY` for the full RMUC/Warp integration test. It starts a bounded session in a fresh output directory, checks actual executor success/cancellation/replacement, complete reset and a fresh goal afterward, verifies the custom plugin is loaded in each RViz process, and writes `verification.json`. It also checks that old server nodes, the retired private action and Nav2 implementation libraries are absent from both epochs. It uses `--no-gamepad` to exercise execution without a physical controller.

## Standalone course rebuild

The **private** RMUC v1 input directory contains `rmuc_2026.stl` (already in metres), `map.yaml`, `rmuc_2026.pgm`, `map.pcd`, and the selected MuJoCo `world.yaml`, not the legacy multi-world registry. `manifest.yaml` must specify `format: rmuc-2026-v1`, `units: metres` and `revision` identifying the source and local overrides. Keep the license and original conversion notes with the bundle; the STL has no inferred redistribution rights. Do not commit the bundle. Its file identities are checked against the surveyed set before conversion. The input PCD is verified for bundle identity. The installed PCD is generated from the optical OBJ, with its source and output hashes recorded in `SOURCE`. The installed converter accepts the directory directly and refuses an existing destination.

```bash
dist/sentry/bin/sentry-convert-rmuc "$PRIVATE_BUNDLE" "$out/rebuilt"
python3 tests/navigation/rmuc.py dist/sentry "$PRIVATE_BUNDLE"
```

## Single RMUC tunnel run

Use the local ROS isolation instructions above and a build with the simulation
tunnel policy, navigation status publisher and ground truth enabled. Set
`NAVIGATION_PREFIX` to select another navigation installation.

```bash
python3 tests/navigation/tunnel_run.py home_left 1 --spawn 11.25 13.41 .08 1.5707963267948966 --goal 17.1 13.41 --contacts
# Set run to the fresh output directory printed on the first line.
python3 tests/navigation/tunnel_run.py home_left 1 --goal 17.1 13.41 --replay "$run"
python3 tests/navigation/tunnel_contacts.py "$run"/contacts-*.tsv --tunnel home_left
python3 tests/navigation/tunnel_localization.py "$run"
```

The direction is +1 or -1 along the configured axis. Spawn is x/y/z in metres,
then yaw in radians. The map goal has yaw zero. The default simulation deadline
is 34 s from startup (`--limit`), and `--seed` sets the rotor seed only.
Replay takes the same tunnel, direction, goal and deadline. Historical recordings
without case.json use the checkout's world.yaml and require the original arguments.
Status timestamps use the last observed simulation odometry stamp. Pose feedback,
CSV and TF keep their own simulation timestamps.

The score exits 0 for a measured crossing with original goal success, 1 for
a failed task or wrong route and 2 for insufficient evidence. Each interval
uses its left endpoint speed and actual duration. A gap over 5 ms breaks
continuity. A retreat behind a crossed approach or entry resets that attempt.
An unobserved approach leaves passage and slow times null, even after an exit.
Check `continuity_ok`, the separate contact report and localization verdict
before drawing safety conclusions. Only `--contacts` requests the optional native
trace for this directory. The contact command exits 2 for incomplete coverage.
A complete report can still contain collisions. Localization compares TF to
truth offline, marks missing evidence insufficient and retains corrective jumps.

## Four-tunnel regression and isolated diagnostics

Run in the same dedicated localhost ROS domain as a single run. Reserve a
different domain for each concurrent process. These tests require the current
simulation workspace, including the surveyed RMUC collision mesh, the installed
navigation controller, the simulation runtime in ros/sentry_sim_runtime and
the matching native ROS view with reset support. The SDL probe relinks the
current Ninja build using build/compile_commands.json. Source ROS Jazzy and
the navigation installation's local_setup.bash for the callback and SDL tests.

```bash
python3 tests/navigation/tunnel_matrix.py
python3 tests/navigation/tunnel_matrix.py --case lower_right -1
# Set batch to the first directory printed by the matrix runner.
python3 tests/navigation/tunnel_matrix.py --replay "$batch"
python3 tests/navigation/tunnel_handoff.py "$batch"/*.log
cmake --build build --target sentry-tunnel-brake-check
python3 tests/navigation/tunnel_faults.py
python3 tests/navigation/handoff_checks.py
python3 tests/navigation/tunnel_operator.py direct managed cancel
bash tests/navigation/check_clearance.bash
python3 tests/navigation/tunnel_recheck_capture.py
```

A batch stores its plan before launch and retains a log and exit code for
each completed attempt. Replays write new summaries. The matrix returns 1
for any failure or unverified result, including provisional localization.
Contacts cover all four portals. The next nonzero native sample after a
handoff can still reflect an earlier command. The fault probe uses synthetic
feedback with real physics. The SDL probe uses a scripted executor. Both
report failed checks separately from normal navigation. To replay a captured
localization input, run tunnel_recheck_solver.py with the recheck directory.

### RMUC 2026 stationary patrol startup

The standard RMUC navigation and full mission declares the left half before launch.
Set `SENTRY_RMUC_START_SIDE=right` for a right-side start or `all` for an unrestricted
search. Overriding spawn X, assets or the model directory removes the implicit left
prior. No coordinates are passed to GICP. The region only constrains cold start.

Run the following command without a goal and leave the robot stationary for at
least 20 simulation seconds. Close the simulator and check the printed run directory.

```bash
./run.bash --scene rmuc-2026 --phase full --gui --rviz --lidar-backend warp --no-gamepad
python3 tests/navigation/check_patrol_start.py output/navigation-<run-id>
```

The check uses the default left half. It measures joint excursion from the 4 s
localization warm-up boundary, verifies patrol resumed and checks the GICP
map-to-camera_init corrections. It reports peak deviation from first fix
separately from changes in the mean over complete four-second patrol turns.
The regression limits are 10 cm and 1° peak, and 5 cm between turn means.

For RMUC 2026 full runs with experiments enabled, the optional
`rmuc-navigation.registration` block in `config/experiment.yaml` sets the
target and source voxel sizes to 0.05 m and 0.15 m and fits planes with 10
neighbors. Check the generated `gicp.yaml` for the effective values. Omitting
the block or disabling experiments preserves the 0.10 m target baseline.
Keep the eigenvalue ratio threshold at 0.18 for this comparison. Tightening
it globally also changes coarse matching and can break cold start.
