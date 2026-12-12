# MuJoCo / ROS 2 Jazzy navigation integration

The native MuJoCo entry owns physics, the simulation clock, ideal sensors and
joint feedback. Installed Point-LIO, GICP, MINCO/MPC, ROGMap, Nav2, readiness and
tunnel nodes are loaded from the selected installation. This batch includes explicitly authorized
clock fixes in the navigation workspace. All generated configuration,
logs, temporary files and provenance are written beneath `--output`.

## Build and install

Host dependencies are ROS 2 Jazzy, the installed navigation workspace, a MuJoCo
4.1 C SDK, TinyXML2, yaml-cpp, PNG, EGL/OpenGL and X11. The optional Warp backend
also needs a CUDA GPU and a Python environment with `mujoco-lidar[warp]`.
The navigation workspace must already be built. The launcher checks its package
origins, messages, Point-LIO component registration and shared-library linkage.

```sh
source /opt/ros/jazzy/setup.bash
source /path/to/navigation/install/local_setup.bash
cmake -S . -B build-ros -G Ninja -DSENTRY_WITH_ROS=ON \
  -DMUJOCO_ROOT=/path/to/mujoco-4.1.0
cmake --build build-ros -j4
cmake --install build-ros --prefix /path/to/sentry-install
```

Move the entire installation directory together. Use `./run.bash` for project
configuration or `bin/sentry-sim` for installed configuration. Both start the
standalone simulator by default. A ROS-free build uses `-DSENTRY_WITH_ROS=OFF`.

## Start a session

Set `navigation.enabled: true` in the selected `launch.yaml` (`config/launch.yaml`
for development, `share/sentry/config/launch.yaml` in the package) and restart.
Use `--headless` to override `gui.enabled: true` for a single run.

```sh
/path/to/sentry-install/bin/sentry-sim \
  --navigation-prefix /path/to/navigation/install \
  --output /path/to/run-output \
  --phase full --world rmuc-2026 --gui --rviz \
  --lidar-backend warp --lidar-python /path/to/warp-venv/bin/python
```

`--gui` displays the live ROS-owned MuJoCo session. Drag to orbit, right-drag to
pan, and scroll to zoom. Space pauses or resumes the shared simulation clock,
R resets the complete session, V switches between following the robot and the
whole field, and Esc or closing the MuJoCo window ends the session. Chassis
commands still come from ROS. `--rviz` opens a matching navigation view with the
map, Point-LIO cloud, chassis estimate, path and Nav2 goal tool. The launcher
cleans up RViz with the session and recreates it on reset. Without `--gui` or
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
(adds the installed readiness gate and automatic tunnel action). Worlds are
`simple`, `simple-tunnel` and `rmuc-2026`. These phases make intermediate
acceptance scenarios reproducible. Select `--lidar-backend cpu` for CPU rays.
Warp errors are reported directly; the selected backend is recorded.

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
motion uses the installed passage command and its single speed-policy path.

## Clock, measurements and coordinate ownership

Control runs at 1 ms simulation intervals. Physics defaults to 0.1 ms contact
substeps, or one step per control tick with `--contact-step 0.001`. IMU and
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
The adapter imports the installed posture sequencer and evaluates measured
feedback. ROS folding uses `fold-kp=250` Nm/rad because the standalone value 65
has a gravity-loaded equilibrium error beyond the sequencer's 0.01 rad tolerance.
Standalone configuration retains its established defaults. The ROS reference
trajectory uses the installed 1.6 rad/s speed bound and 8 rad/s² acceleration.

## Timing limits and evidence

The requested rate limits wall pacing; it is not a promise of real-time
performance. Exact RMUC triangle contact and raycasting can run substantially
below 1x. The native log records simulation seconds, wall seconds and achieved
rate. The fixed rigid world geometry cache avoids recomputing invariant flex
vertices; physical robot contacts and dynamics are still solved every substep.

`--contact-step 0.001` selects a 1 ms physics step, matching the 1 kHz
control/IMU tick, for faster desktop interaction. The user's manual startup
script selects this setting. `--contact-step 0.0001` restores the finer contact
step for comparison. Steps must divide the control tick exactly and cannot
exceed 1 ms. The selected step is recorded in each run's provenance; previous
0.1 ms contact acceptance results do not establish accuracy at 1 ms.
The general defaults retain the 0.1 ms precision baseline. At 1 ms, the
current contact model has failed the existing slope-rotor and lateral-motion
accuracy checks. The complete RMUC desktop trial also showed stationary yaw
oscillation that repeatedly interrupted the chassis-settle readiness condition.
Use the finer step for those acceptance checks until 1 ms contact stability is
resolved; the readiness thresholds remain active.

Navigation consumers must use the repaired installation built for this batch.
MPC checks ROS stamp ages when simulated time is active; physical deployments
retain the wall-clock receipt guard. GICP initialization and tunnel motion/posture
waits use the node clock. Transport response and teardown waits remain bounded by
wall time. Physics, command timeout, measurements and these strategy deadlines
therefore pause with `/clock`. RMUC uses the source world's 0.1 m/s passage speed;
the simple tunnel uses 0.25 m/s. The hardware profile’s 0.1 m/s output deadband
prevents small startup requests from advancing a long RMUC trajectory; the
MuJoCo override uses the controller’s 0.02 m/s default because ideal simulated
motors do not have that hardware deadband. Each run audits the selected workspace relative
to its state at launch, after the authorized repairs have been applied.

During variable rotation, the command adapter can predict the current body yaw
from its latest measured angular velocity and the TF timestamp. The MuJoCo
profile enables this bounded compensation so a fixed world direction is not
rotated by localization transport latency. Feedback older than the command
timeout stops translation. Other profiles keep the adapter's existing default.

`run.json`, `simulation.csv`, its `.run.txt` run settings, sensor/config YAML,
GICP and MPC CSV, ROS logs, and workspace audit snapshots stay within the output.
CSV distinguishes requested, shaped-command and measured translation velocities.
The public acceptance runner adds `trajectories.json`, action checks and aligned
localization error summaries. Its packaged `sentry-tf-audit` helper records actual
DDS publisher identities for each TF edge and `/clock`, separately for every
reset epoch. It rejects duplicate broadcasters even when they use identical
parent and child names. Failed launcher runs retain their trajectories and exit code:

```sh
source /opt/ros/jazzy/setup.bash
source /path/to/navigation/install/local_setup.bash
ROS_DOMAIN_ID=97 /path/to/sentry-install/bin/check-ros-integration \
  --navigation-prefix /path/to/navigation/install \
  --binary /path/to/sentry-install/libexec/sentry-ros \
  --scenario navigation --backend cpu --output-parent /path/to/acceptance
```

For Warp acceptance, pass `--lidar-python /path/to/warp-venv/bin/python` or set
`SENTRY_LIDAR_PYTHON`.

Scenarios include bridge, motion, axes, lio, dynamic, frames, navigation,
posture, tunnel_physics, tunnel, rmuc_navigation, rmuc_tunnel, lifecycle,
missing_joints, missing_lio and rmuc_lifecycle. Run heavy RMUC scenarios sequentially for
reproducible timing. The navigation checkout audit must remain unchanged.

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
