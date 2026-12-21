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

The **private** RMUC v1 input directory contains `rmuc_2026.stl` (already in metres), `map.yaml`, `rmuc_2026.pgm`, `map.pcd`, and the selected MuJoCo `world.yaml`, not the legacy multi-world registry. `manifest.yaml` must specify `format: rmuc-2026-v1`, `units: metres` and `revision` identifying the source and local overrides. Keep the license and original conversion notes with the bundle; the STL has no inferred redistribution rights. Do not commit the bundle. Its file identities are checked against the surveyed set before conversion. The installed converter accepts the directory directly and refuses an existing destination.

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
