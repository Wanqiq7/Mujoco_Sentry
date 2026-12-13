# MuJoCo / ROS 2 Jazzy navigation integration

The native MuJoCo entry owns physics, the simulation clock, ideal sensors and
joint feedback. Installed Point-LIO, GICP, MINCO/MPC, ROGMap, Nav2 and
tunnel nodes are loaded from the selected installation. The local readiness adapter
checks healthy joint feedback, chassis settling, localization and TF before starting
Nav2. Startup does not require yaw/pitch or the folding linkage to converge to a fixed
normal pose; the tunnel action checks posture completion when executing a passage.
Normal MPC velocity forwarding and gamepad navigation likewise do not require a fixed
normal gimbal pose. Fresh fault-free feedback is required; folded passage commands
still require completed folding.
For MuJoCo folded posture, the main linkage and its two mimic joints no longer
need target error below 0.010 rad to release passage. All posture joints must
still settle within a 0.001 rad span for 0.25 simulation seconds, and pitch and
big yaw retain their 0.010 rad target checks. Status reports the actual linkage
error as `fold_error_rad`, the remaining target gate as `readiness_error_rad`,
and the actual error across all joints as `max_error_rad`.
All generated configuration,
logs, temporary files and provenance are written beneath `--output`.

## Build and install

Host dependencies are ROS 2 Jazzy, the installed navigation workspace, a MuJoCo
4.1 C SDK, TinyXML2, yaml-cpp, PNG, SDL2 development files, EGL/OpenGL and X11. The optional Warp backend
also needs a CUDA GPU and a Python environment with `mujoco-lidar[warp]`.
The navigation workspace must already be built. The launcher checks its package
origins, messages, Point-LIO component registration and shared-library linkage.

```sh
# For a non-default navigation installation, set this for build and run:
# export NAVIGATION_PREFIX=/path/to/navigation/install
./build.bash
```

The build uses the selected Jazzy overlay without rebuilding it. See
`./build.bash --help` for location and parallelism overrides. Use `./run.bash`
for project configuration or `bin/sentry-sim` for the installed configuration.
Both start the standalone simulator by default. To deploy, copy the entire
installation; see `DEPLOYMENT.md` in its root for runtime requirements.

Both interactive windows and both scenes use the same complete SDL2-to-firmware
remote input by default (`gamepad.enabled` in `launch.yaml`, overridden by
`--gamepad` or `--no-gamepad`). Left stick supplies ET08A CH4/CH2 translation;
right stick supplies shared chassis Wz/gimbal Yaw and gimbal Pitch. D-pad
up/right/down selects RELAX/FOLLOW/ROTOR; LB/RB selects manual/AUTONAV chassis;
A/B requests unfold/fold through firmware interlocks; X/Y selects manual/vision
gimbal independently. No weapon controls are assigned. The firmware owns speed
scaling and motion transitions. Both sticks must center on connection/resume;
the first snapshot is RELAX. Select FOLLOW or ROTOR explicitly to drive.

All gamepad ROS sessions retain the public `/navigate_to_pose` destination on
manual takeover and restart navigation from the current pose after returning to
AUTONAV. `--ros-handover` is a compatibility alias for this same path. Plain
`/sim/cmd_vel` is gated in these sessions. Normal unfolded posture targets release
yaw/pitch to the independent gimbal selector; posture coordination remains active
during folding transitions. Without vision input, the firmware retains manual
right-stick fallback even when vision is selected. Navigation expiry keeps AUTONAV selected and commands zero velocity.
Fresh commands resume motion. LB returns control to the sticks. Losing a controller after it takes ownership
keeps the RC link offline until a centered reconnection; it does not resume old
navigation commands. Without a controller, the original ROS startup is retained.

## Start a session

Set `navigation.enabled: true` in the selected `launch.yaml` (`config/launch.yaml`
for development, `share/sentry/config/launch.yaml` in the package) and restart.
Use `--headless` to override `gui.enabled: true` for a single run. No rebuild is needed. The navigation prefix defaults
to `$HOME/Sentry/navi_minco_bit_jazzy/install`; override it with
`NAVIGATION_PREFIX` or `--navigation-prefix`. The default run directory is
`output/navigation-<timestamp>` under the current working directory.

```sh
./dist/sentry/bin/sentry-sim --scene rmuc-2026 --gui --rviz \
  --lidar-backend warp --lidar-python /path/to/warp-venv/bin/python
```

`--gui` displays the live ROS-owned MuJoCo session. Drag to orbit, right-drag to
pan, and scroll to zoom. Space pauses or resumes the shared simulation clock,
R resets the complete session, V switches between following the robot and the
whole field, and Esc or closing the MuJoCo window ends the session. Chassis
commands still come from ROS. With `--rviz`, the `navigation` and `full` phases
use the selected navigation install's `navi2/config/our.rviz` layout, including
its map, TF, planner, controller, GICP and ROGMAP displays, tools and camera.
The registered Point-LIO cloud is enabled for simulation. RViz can open before
`/map` is published during localization warm-up. The `bridge` and `lio` phases
keep their lightweight view without requiring `navi2`.

For `--scene slalom --phase navigation --rviz`, install `waypoint_editor` in the
same prefix. The view focuses on (5.5, 4.0) and preloads the installed
`navi2/maps/slalom/waypoints.csv` in the editor. Each epoch gets a local
`navigation.rviz` and, for slalom, `slalom-waypoints.csv`. Reset recreates RViz
from the startup snapshot; restart to pick up changes in the navigation install.
The launcher closes RViz when the session ends. Without `--gui` or
`--headless`, the launcher follows `gui.enabled` (default: true). Both the live
window and `--rviz` require a desktop DISPLAY.

A deployed `--navigation-prefix` needs a working Jazzy installation, not a
source checkout. Copy a self-contained navigation install, not symlinks back to
a development machine. `--preflight` checks dependencies without starting physics.
Use a fresh `--output` directory outside the prefix and any audited checkout.

The launcher compares the installation before and after each run. For the
standard development layout (`~/Sentry/navi_minco_bit_jazzy/install`) it also
audits the enclosing Git checkout, including nested repositories and staging
state. For a custom prefix, pass `--navigation-workspace` to include its source
checkout in the audit. An explicitly selected invalid checkout is an error.

Phases are `bridge` (physics, sensors, joint adapter), `lio` (adds real
Point-LIO), `navigation` (adds navigation without automatic folding), and `full`
(default; adds the MuJoCo readiness adapter and automatic tunnel action). Worlds are
`simple`, `simple-tunnel` and `rmuc-2026`. These phases make intermediate
acceptance scenarios reproducible. Select `--lidar-backend cpu` for CPU rays.
Warp errors are reported directly; the selected backend is recorded.

Both launch modes default to the template scene. `--scene` selects the environment and navigation resources together, with `--world` accepted as an alias. Scene spawn defaults come from `assets/worlds/scenes.yaml`.

The RMUC spawn is `(4.6, 7.3, 0.143 m, yaw 0.04 rad)` in map coordinates. Override
it with `--spawn-x`, `--spawn-y`, `--spawn-z`, `--spawn-yaw`. The simple tunnel has
roof x `[1,2]`, y `[-2.4,-1.5]`, underside z `0.27 m`, and clearance lines x
`0.5` and `2.5`. A useful simple start is `--spawn-y -1.95`. The unmodified
RMUC 2D map, PCD and original tunnel geometry ship in `assets/worlds/rmuc-2026`.

Source the same ROS environment in a second terminal, then use the original
public interfaces:

```sh
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 9.86, y: 0.8}, orientation: {w: 1.0}}}}'
ros2 topic pub --once /sentry/gimbal/posture std_msgs/msg/String '{data: folded}'
ros2 topic pub --once /sentry/gimbal/posture std_msgs/msg/String '{data: normal}'
ros2 topic pub --once /sim/pause std_msgs/msg/Bool '{data: true}'
ros2 topic pub --once /sim/pause std_msgs/msg/Bool '{data: false}'
ros2 topic pub --once /sim/rate std_msgs/msg/Float64 '{data: 2.0}'
ros2 topic pub --once /sim/reset std_msgs/msg/Empty '{}'
```

Ctrl-C stops the owned process groups. Reset ends the current native process and
all owned consumers, then starts a fresh epoch in `epoch-001`, etc. Localization,
TF buffers, actuator commands, random state and partially collected scans are
recreated. Reset reuses the compiled world, launch settings, simulation and
experiment values, and navigation parameter templates captured at startup.
Exit and run `bin/sentry-sim` again to load edits. `lifecycle.json` records the
epochs. The launcher does not stop other ROS processes or replay their inputs.
Use a dedicated `ROS_DOMAIN_ID` and control message timing when comparing runs.

`/sim/cmd_vel` is a `geometry_msgs/Twist` in `base_link`. `/sim/motion_mode`
selects `navigation` or `rotor`. The native entry exclusively owns this session's
control input. A missing command for 0.25 simulation seconds clears the request
and brakes through the shared controller. The installed command adapter converts
`/cmd_vel_mpc` from `camera_init` to the physical chassis frame. Automatic tunnel
motion reuses the installed sequencer through a MuJoCo-owned adapter. Per-direction
heading offsets in `world.yaml` change the passage attitude while preserving the
world-space centerline and commands. The RMUC lower-left reverse crossing uses a
45-degree front-heading offset in both directions and a 1.5 m/s passage speed to
keep the omni wheels loaded across the concave ramp. It centers and aligns at the
entry before advancing. If progress stops for 2 simulated seconds, it retreats
0.3 m and retries, with at most five recoveries and a 2.0 m/s recovery speed bound.

## Clock, measurements and coordinate ownership

Control and physics run at fixed 1 ms simulation intervals, with one physics
integration per control tick. IMU and
actual big-yaw feedback are 1000 Hz; complete gimbal feedback is 200 Hz. Each
10 Hz Livox frame has ten 2400-ray segments acquired 10 ms apart. All rays in a
segment share its actual acquisition pose. Invalid returns are removed while
retaining original slots and nanosecond offsets. The ideal IMU is co-located and
aligned with the CAD scan origin; it measures specific acceleration, including
motion at that point. Sensor mounting and blind-filter parameters are derived
from the generated CAD model and recorded in `sensor-contract.yaml`.

Point-LIO owns `camera_init -> base_link` and its own related localization TF.
For simple worlds the launcher defines the initial `map -> camera_init` relation.
For RMUC, the launcher owns identity `map -> pcd_map`, and GICP owns
`pcd_map -> camera_init`. The gimbal adapter owns `base_link -> gimbal_front`.
`/sim/ground_truth/odom` is an independent `sim_world` measurement for evaluation.
The RMUC profile requires GICP's independent registration windows to pass both
quality and stability checks before it publishes localization TF. Its known
spawn is an initial guess; timeout fallback cannot release this profile.

The shared firmware Gimbal implementation receives optional calibrated joint
references and keeps its existing limits, solver and motor submission path.
The MuJoCo adapter requests the folded pose directly: it no longer waits for
legacy `raise_before_yaw` or `align_for_fold` stages, and lowering is allowed
while yaw aligns. Reference motion still uses the installed 1.6 rad/s speed
bound and 8 rad/s² acceleration. Final readiness still uses measured joint
error below 0.01 rad and a 0.25 s settling interval from the installed sequencer.
Incomplete folding continues to block passage velocity.

CAD posture references also bypass the normal aiming pitch window. The folded
`yaw_joint5=0` pose maps to encoder 1.6 rad, outside that window. The physical
joint range still applies. Releasing posture control restores the configured
aiming pitch limit; changing that setting during posture control takes effect
when posture control is released.

The default run uses the imported firmware fold SMC, recorded as
`fold-controller: firmware-smc` in `simulation.csv.run.txt`. No ROS-specific
`fold-kp=250` override is applied. The previous description of that override
was outdated.

## Timing and run output

The requested rate limits wall pacing; it is not a promise of real-time
performance. Exact RMUC triangle contact and raycasting can run substantially
below 1x. The native log records simulation seconds, wall seconds and achieved
rate. The fixed rigid world geometry cache avoids recomputing invariant flex
vertices; physical robot contacts and dynamics are still solved every 1 ms step.

Physics and control use a fixed 1 ms period. Scene models use smooth finite wheel
collision envelopes, with separate contact-frame friction coefficients along
wheel rotation and passive-roller motion. CAD visual meshes, masses and inertias
stay unchanged. Native contact forces supply the wheel-support and slip telemetry.
Procedural analytic ramp examples retain the coupled implicit friction solver.

Navigation consumers must support ROS simulated time.
MPC checks ROS stamp ages when simulated time is active; physical deployments
retain the wall-clock receipt guard. GICP initialization and tunnel motion/posture
waits use the node clock. Transport response and teardown waits remain bounded by
wall time. Physics, command timeout, measurements and these strategy deadlines
therefore pause with `/clock`. RMUC uses the validated 1.5 m/s passage speed;
the simple tunnel uses 0.25 m/s. The hardware profile’s 0.1 m/s output deadband
prevents small startup requests from advancing a long RMUC trajectory; the
MuJoCo override uses the controller’s 0.02 m/s default because ideal simulated
motors do not have that hardware deadband. Each run audits the selected workspace relative
to its state at launch.

During variable rotation, the command adapter can predict the current body yaw
from its latest measured angular velocity and the TF timestamp. The MuJoCo
profile enables this bounded compensation so a fixed world direction is not
rotated by localization transport latency. Feedback older than the command
timeout stops translation. Other profiles keep the adapter's existing default.

`run.json`, `simulation.csv`, its `.run.txt` run settings, sensor/config YAML,
GICP and MPC CSV, ROS logs, and workspace audit snapshots stay within the output.
CSV distinguishes requested, shaped-command and measured translation velocities.
Common startup errors identify the missing navigation setup file,
message package, Point-LIO component/library, or Warp Python/CUDA dependency.
Run `--preflight` to check the selected navigation installation. A Warp startup
failure exits with its diagnostic and does not switch backends. Install/build
the required dependencies explicitly, then retry with a fresh output directory.

`sentry-convert-rmuc SOURCE_STL DESTINATION --simulation-share SOURCE_PACKAGE`
recreates the packaged optical/collision mesh, map, PCD and world metadata from
read-only source resources. `SOURCE` records original hashes and the conversion.
The upstream RMUC asset license is unspecified in the source package; provenance
records that fact. MuJoCo-LiDAR's MIT license ships with the scan pattern.
