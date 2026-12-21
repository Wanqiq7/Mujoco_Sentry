# Sentry MuJoCo — Linux installation

Run from any working directory:

```sh
/path/to/this-directory/bin/sentry-sim
/path/to/this-directory/bin/sentry-sim --headless --duration 10 --csv results.csv
/path/to/this-directory/bin/sentry-sim --headless --duration 2 --move-profile step --no-lidar --csv step.csv
/path/to/this-directory/bin/sentry-sim --duration 2 --snapshot-dir frames --render-video patrol.mp4
```

Move this entire directory together. Programs, libraries, ffmpeg, configuration
and CAD assets are resolved relative to the launcher. No firmware/CAD checkout is required. The default GPU LiDAR needs the
Python/Warp environment described below; `--lidar-backend cpu` is Python-free. The host provides Linux/glibc and graphics drivers.

Startup configuration: `share/sentry/config/launch.yaml`. With
`navigation.enabled: false` (default), the launcher does not load ROS or check any
navigation workspace. Set it to `true` to start ROS navigation with the same
command; see `share/sentry/ROS.md` for dependencies and options. To use a different
startup file pass `--launch-config YAML`. Set `gui.enabled: false` to run without
a window. Optional top-level `duration` is in seconds for bounded runs. `--gui`,
`--headless` and `--duration SEC` override these settings for one run only.

Simulation configuration: `share/sentry/config/simulation.yaml` or `--config YAML`.
Relative paths use the caller's working directory. Both selected configuration
paths are printed at startup. Runtime options cannot override shared parameters.
Control gains and protection settings are embedded at build time from the selected
firmware. By default power clipping is enabled and power control uses its offline
policy unless `--referee-power-w` and `--referee-buffer-j` are both provided.
Dependency notes: `share/sentry/provenance/SOURCES.md`.
Third-party notices: `share/sentry/licenses/`.
Use `bin/sentry-sim --help` for options. W/A/S/D move; P pauses; R resets; O/X
request firmware rotor mode; H/G open panels; V changes camera; Esc exits.

MID360 is enabled by default (10 Hz, 24,000 rays/scan, Warp/CUDA GPU backend). The cyan
points show the latest scan. Export it in world coordinates (metres) with
`bin/sentry-sim --headless --duration 1 --lidar-ply mid360.ply`. Use `--no-lidar`
to disable scanning. Scans are ideal single-pose geometry returns without
intensity or within-scan motion distortion. Scan data and MIT license are in
`share/sentry/assets/lidar/`.

The GPU worker uses `~/.local/opt/mujoco-lidar-venv/bin/python` by default.
Install `mujoco-lidar[warp]` there, or select an existing environment with
`--lidar-python /path/to/python` / `SENTRY_LIDAR_PYTHON`. CUDA-capable NVIDIA
hardware and a compatible driver are required. GPU failure is an error; use
`--lidar-backend cpu` to explicitly choose the native CPU implementation.
