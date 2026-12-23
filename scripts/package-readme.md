# Sentry MuJoCo — Linux installation

Run from any working directory:

```sh
/path/to/this-directory/bin/sentry-sim
/path/to/this-directory/bin/sentry-sim --headless --duration 10 --csv results.csv
/path/to/this-directory/bin/sentry-sim --headless --duration 2 --move-profile step --no-lidar --csv step.csv
/path/to/this-directory/bin/sentry-sim --duration 2 --snapshot-dir frames --render-video patrol.mp4
```

Move this entire directory together. Programs, libraries, ffmpeg, configuration
and CAD assets are resolved relative to the launcher. No firmware/CAD checkout
is required. The GPU LiDAR uses the packaged C++ module and Warp native library.
The host provides Linux/glibc and graphics drivers.

For standalone runs, set `navigation.enabled: false` in
`share/sentry/config/launch.yaml`. This skips ROS and navigation workspace checks.
With navigation enabled, the launcher also needs ROS and Python.
See `share/sentry/ROS.md` for dependencies and options. To use a different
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

MID360 is enabled by default (10 Hz, 24,000 rays/scan). The cyan
points show the latest scan. Export it in world coordinates (metres) with
`bin/sentry-sim --headless --duration 1 --lidar-ply mid360.ply`. Use `--no-lidar`
to disable scanning. Scans are ideal single-pose geometry returns without
intensity or within-scan motion distortion. Scan data and MIT license are in
`share/sentry/assets/lidar/`.

The packaged GPU module requires an sm_89 NVIDIA GPU and a compatible CUDA
driver. GPU errors stop the scan. Use `--lidar-backend cpu` to choose the native
CPU implementation. The installed scanner does not start Python.
