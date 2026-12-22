# MuJoCo / ROS 2 Jazzy navigation integration

The native MuJoCo entry owns physics, the simulation clock, ideal sensors and
joint feedback. The session loads Point-LIO, GICP, MINCO/MPC, ROGMap and the
custom navigation executor from the selected installation. The executor
activates through its normal startup. The local adapters convert coordinate
frames, route velocity by control ownership and request CAD posture transitions.
MuJoCo adds no posture, clearance or feedback-age interlocks to that routing.
The simulated chassis uses the firmware HostData command tracker and CMD
arbitration. Generated configuration, logs and provenance stay under `--output`.

## Build and install

Host dependencies are ROS 2 Jazzy, the installed navigation workspace, a MuJoCo
4.1 C SDK, TinyXML2, yaml-cpp, PNG, SDL2 development files, EGL/OpenGL and X11. The optional Warp backend
also needs a CUDA GPU and a Python environment with `mujoco-lidar[warp]`.
The navigation workspace must already be built. The launcher checks its package
origins, action/lifecycle interfaces, Point-LIO component registration, the
custom executor profile and shared-library linkage of both Point-LIO and
`nav_executor`. Navigation requires the `nav_executor.ros__parameters` profile;
old or mixed multi-server profiles are rejected before a session starts.

The required navigation packages are `navi2` (the custom executor),
`minco_planner`, `minco_controller`, `point_lio`, `livox_ros_driver2` and
`ros_interfaces`, plus `icp_relocalization` for RMUC and `waypoint_editor` for
the slalom editor. `navi2/launch/navigation_launch.py` remains the shared custom
executor entry. The simulator no longer passes retired composition/container
arguments or starts separate map servers or lifecycle managers. The executor
owns its prior map and activates with its launch `autostart` setting.

`ros_interfaces` provides the public navigation action/message contract. Nav2 planner/controller,
behavior-tree, map-server, lifecycle-manager, `nav2_msgs` and RViz implementations are not
runtime dependencies. Posture sequencing uses the Python standard library;
retired Gazebo model/GUI generators and their direct NumPy/SciPy imports have
been removed. Offline map tools may still use NumPy.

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
scaling and motion transitions. The first snapshot uses the current axes and
buttons. The default motion selector is RELAX until FOLLOW or ROTOR is selected.
Window focus and playback pause do not change the remote selector.

All gamepad ROS sessions retain the public `/navigate_to_pose` destination on
manual takeover and restart navigation from the current pose after returning to
AUTONAV. `--ros-handover` is a compatibility alias for this same path. Plain
`/sim/cmd_vel` is gated in these sessions. Posture requests supply only the lifter
selection; yaw/pitch remain under the independent firmware gimbal selector,
including during folding transitions. Without vision input, the firmware retains manual
right-stick fallback even when vision is selected. The firmware's command timeout keeps AUTONAV selected and outputs zero
chassis velocity. A new valid command resumes motion. LB returns control to the
sticks. Losing a controller after it takes ownership reports the RC link offline
to firmware. Reconnection uses the new device state. Without gamepad input, the session supplies an online virtual receiver with centered
sticks, SA up, SB middle, SC up and SD down. The formal application selects
navigation plus gimbal patrol and launcher safety. Reset restores the same
upper selection. Gamepad X/Y still selects SC middle/down for manual/vision.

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
its map, TF, MINCO/MPC, GICP and ROGMAP displays and camera. Generated views remove
the retired Nav2 server displays, panel, goal tools and saved panel dock state.
The executor's inflation map remains available on `/global_costmap/costmap`.
The registered Point-LIO cloud is enabled for simulation. RViz can open before
`/map` is published during localization warm-up. The `bridge` and `lio` phases
keep their lightweight view without requiring `navi2`.

The **Sentry Navigation** panel shows the custom executor's lifecycle, task
state, fresh distance feedback, handover state, selected goal and action result.
Use **Navigation Goal** in the toolbar (shortcut G), or **Pick goal on map** in
the panel, then click and drag to choose position and heading. The fixed frame
must be `map`. Alternatively enter X/Y in metres and heading in degrees, then
press **Send goal**. **Cancel goal** cancels the panel's current request and any
queued replacement. A replacement waits for the previous goal to finish stopping;
the most recent selection wins. Cancellation also covers goals still awaiting
acceptance. The control process retains the public `/navigate_to_pose` action,
including gamepad handover and tunnel coordination.

The panel and map tool come from the simulator's installed `sentry_rviz_plugins`
package. RViz discovers this package from the simulator installation without
changing the selected navigation installation. The old Nav2 RViz library is not
loaded by these views; `ros_interfaces/action/NavigateToPose` provides the public
message contract. Executor state comes from `/nav_executor/get_state`; progress
comes from the executor's action feedback. Controls and reports use
`/sentry/rviz/goal_pose`, `/sentry/rviz/cancel` and `/sentry/navigation/status`.
Reports expire after two wall seconds, including while simulation time is paused.
Expired reports disable controls until fresh state arrives. Navigation controls
run in `navigation` and `full`; sensor-only phases contain no navigation panel.

The public action remains `/navigate_to_pose`. In `full`, tunnel coordination
uses `/sentry/simulation/executor_navigate_to_pose` for the underlying executor;
gamepad handover uses `/sim/gamepad/navigation_backend` for its next layer.
These internal destinations are shared constants. Progress always comes from
the executor's actual action endpoint, including `navigation` with gamepad
handover enabled.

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
(default; adds the automatic tunnel action). Worlds are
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
ros2 action send_goal /navigate_to_pose ros_interfaces/action/NavigateToPose \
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
control input. Delivered commands go through the firmware HostData tracker,
whose current command timeout is 150 ms of simulation time. The command adapter converts
`/cmd_vel_mpc` from `camera_init` to the physical chassis frame. The MuJoCo sequencer uses the scene's
passage speed and calibrated per-direction headings. It requests lift descent
independently of the MPC tunnel flag when roof distance falls below the larger
of 2.5 m and 1.25 s of measured travel plus 0.65 m. A second trigger uses the
clearance line with a 1.8 m minimum lead for long ramps.

Within 0.4 m before the entry and 0.22 m of the centerline, the passage loop
claims velocity ownership before canceling the entry action. It continues to
steer through cancellation. The controller uses the configured longitudinal
speed, with lateral and heading corrections. After 2 s without forward
progress it can retreat 0.55 m up to five times. Crossing the exit releases
passage control to MPC and requests the normal posture. The simulated fold
request uses `/sentry/gimbal/posture` and does not publish the shared MPC
behavior flags. Posture telemetry remains available for measuring clearance.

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

The GUI and ROS entry now run the entire official XRobot application in a
separate `sentry-firmware` process. Navigation requests are serialized through
formal HostData packets; gamepad input uses SBUS. The firmware owns parsing,
arbitration, modes, timeout, gimbal allocation, joint protection and fold interlocks.

Posture requests produce only formal lifter commands. Their CAD yaw/pitch fields
do not produce vision targets or force joint references. Normal posture traffic
therefore cannot keep vision artificially online. CAD passage readiness may remain
false when the firmware does not reach the requested yaw/pitch; fold completion
alone does not establish passage readiness. Earlier tunnel
success rates from the direct joint-reference implementation require revalidation.
Controller diagnostics absent from the device contract are recorded as NaN.
The `/sim/firmware/tasks` topic confirms that the complete application is running.

## Timing and run output

The requested rate limits wall pacing; it is not a promise of real-time
performance. Exact RMUC triangle contact and raycasting can run substantially
below 1x. The native log records simulation seconds, wall seconds and achieved
rate. The fixed rigid world geometry cache avoids recomputing invariant flex
vertices; physical robot contacts and dynamics are still solved every 1 ms step.

`--viewer-fps N` selects the window refresh target (1–240 Hz, default 60),
independently of `--fps` for offline video. GLFW events, physics and sensor
publication stay on the owner thread. A separate OpenGL thread renders from
three preallocated scene buffers, replacing an older pending frame when needed;
it never reads the live model or physics data. The exit log includes actual
window FPS as well as achieved simulation rate.

The ROS sensor step retains the complete post-integration forward pass at each
1 ms timestamp. The next step reuses position/velocity stages only while their
state and model options remain unchanged, and recomputes actuation, acceleration,
constraints and acceleration sensors for the new controls before integration.
The full path is used after reset/state edits and for unsupported callbacks,
plugins, activation/history models or integrator options. Raw topology/material
edits through the diagnostic model pointer require an explicit `Session::forward()`.
LiDAR segment acquisition, IMU and joint timestamps retain their original cadence.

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
rotated by localization transport latency. When the samples cannot support
prediction, conversion uses the most recent available transform directly.

`run.json`, `simulation.csv`, its `.run.txt` run settings, sensor/config YAML,
GICP and MPC CSV, ROS logs, and workspace audit snapshots stay within the output.
CSV distinguishes requested, shaped-command and measured translation velocities.
Common startup errors identify the missing navigation setup file,
message package, Point-LIO component/library, or Warp Python/CUDA dependency.
Run `--preflight` to check the selected navigation installation. A Warp startup
failure exits with its diagnostic and does not switch backends. Install/build
the required dependencies explicitly, then retry with a fresh output directory.

`sentry-convert-rmuc SOURCE_STL DESTINATION --simulation-share SOURCE_PACKAGE`
recreates both meshes, the map, PCD and world metadata from read-only resources.
Rendering, LiDAR and GICP use the complete `rmuc_2026.obj`. The converter samples
1,000,093 points by triangle area with a fixed PCG64 seed and writes binary XYZ
PCD. The original v1 PCD is checked for bundle identity only. To regenerate from
a checkout, run `python3 scripts/rmuc_pcd.py assets/worlds/rmuc-2026` before
`./build.bash`. The build checks both hashes against `SOURCE`. Only the rigid flex uses
`rmuc_2026_collision.obj`. For the surveyed v1 STL, this surface omits the
ground markings across the field, including striping, arrows, lettering,
platform graphics and both floating ramp symbols. The converter checks the
STL and the selected triangle geometry before filtering. Other legacy STLs
keep every nondegenerate face. `SOURCE` records the excluded face ranges
in the visual OBJ, counting from zero and excluding each upper bound.
The upstream RMUC asset license is unspecified in the source package; provenance
records that fact. MuJoCo-LiDAR's MIT license ships with the scan pattern.
