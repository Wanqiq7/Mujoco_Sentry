# Sentry MuJoCo — Linux installation

Run from any working directory:

```sh
/path/to/this-directory/bin/sentry-sim
/path/to/this-directory/bin/sentry-sim --headless --duration 10 --csv results.csv
/path/to/this-directory/bin/sentry-sim --headless --duration 10 --slope-angle 13 --variable-rotor --check
/path/to/this-directory/bin/sentry-sim --duration 2 --snapshot-dir frames --render-video patrol.mp4
```

Move this entire directory together. Programs, libraries, ffmpeg, configuration
and CAD assets are resolved relative to the launcher. No Python or firmware/CAD
checkout is required. The host provides Linux/glibc and graphics drivers.

Configuration: `share/sentry/config/simulation.yaml`.
Source provenance: `share/sentry/provenance/`.
Third-party notices: `share/sentry/licenses/`.
Acceptance and review: `share/sentry/validation/`.
Use `bin/sentry-sim --help` for options. W/A/S/D move; P pauses; R resets; O/X
select fixed/variable rotor; H/G open panels; V changes camera; Esc exits.
