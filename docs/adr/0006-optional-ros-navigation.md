---
status: accepted
---

# Optional ROS 2 Jazzy integration owned by MuJoCo

The approved navigation integration specification extends the delivery boundary
in ADR 0004. Standalone simulation, physics, shared control, and model generation
remain C++; the optional integration explicitly requires ROS 2 Jazzy and the
user-selected installed navigation dependencies. ADR 0005's Warp worker remains
the only Python dependency of standalone GPU scanning.

`SENTRY_WITH_ROS=OFF` is the default. `scripts/sentry-ros` owns integration
processes and records the navigation checkout, its build/install content,
submodules, and exact index state before and after a run. Navigation sources and
installed packages are read-only inputs. ROS logs, generated parameters, bytecode
and caches belong in the selected MuJoCo output directory. Missing dependencies
are diagnosed, never rebuilt or patched by the launcher.

`sentry_mujoco` advances the existing Session in 1 ms control periods and at most
0.1 ms contact steps, paced to wall time in external ROS mode. `/clock` and all
measurements use MuJoCo time. `/sim/ground_truth/odom` is the pose of the
`chassis_turntable` origin in `sim_world`; its twist is expressed at that origin
in `base_link`. It is independent of the production estimator and publishes no
physical TF. Point-LIO and GICP retain their existing state/TF ownership.

The user subsequently authorized necessary navigation-side repairs for this
batch. Simulation deadlines in MPC, GICP and the tunnel coordinator therefore
follow the ROS clock; transport and teardown waits remain bounded in wall time.
The integration still treats the resulting installation as a read-only input
during every run. It never rebuilds or patches navigation automatically, and its
before/after audit starts from the explicitly repaired workspace state. Existing
unrelated navigation and firmware edits remain outside these repairs.

The primary acceptance boundary is the public launcher plus actual ROS topics,
TF and actions. The same runner is extended as each dependency-ordered ticket is
implemented; existing native tests remain the lower-level regression boundary.
