# C++ migration acceptance

Date: 2026-12-09. Platform: current Linux x86-64 desktop; MuJoCo 4.1.0,
GLFW 3.4, LibXR snapshot 5161373d, GCC C++20. Raw evidence accompanies this file.
This report is finalized together with the native-only delivery commit.

## Architecture and source ownership

`Session` directly constructs the production `Gimbal`, `Chassis<Omni>`, `CMD`,
and `PowerControl`. Motor adapters and IMU topics contain unit/frame conversion;
control laws, rotor planner, limits and power allocation remain shared source.
Persistent cooperative task stacks advance in registration order on a simulated
clock. Feedback is ideal at 1 kHz; ten 0.1 ms contact/physics substeps hold each
control output. A smaller substep can be selected for convergence diagnostics.

The canonical changes are in the existing firmware workspace's `tools/vendor`
modules. Its pre-existing user edits were preserved. The simulator's copied
snapshot is explicitly refreshed and compiled directly; neither its build nor
runtime invokes the firmware's Python generation tooling. Firmware package and
build tooling remains in the firmware project.

## CAD and compatibility differences

- CAD URDF summed mass: **17.73711361 kg**. The old 0.01 kg artificial free-frame
  inertia was removed, so the current model mass equals the CAD sum. The free
  coordinate frame remains massless.
- Rigid-body controller inertias, excluding numerical joint armatures:
  big Yaw **0.171132**, small Yaw **0.0198439**, Pitch **0.0150899 kg m²**.
  Numerical armatures remain 0.002/0.001/0.001 kg m² respectively. Historical
  parameters that included armature or nominal firmware inertia are not called
  CAD rigid-body inertia.
- Wheel radius **0.06298 m**, axis/center geometry, mass, COM and tensors follow
  the packaged CAD. Gains, contact coefficients, periods and actuator bounds
  reside in `config/simulation.yaml`.
- Floating point control follows the production modules (`float`); MuJoCo and
  contact arithmetic use `double`. Numerical trajectories are therefore not
  expected to be bit-identical to the former independent Python controllers.
- All old CLI names and 36 CSV columns are retained. `--sentry-yaml` now aliases
  the native simulation config schema. O retains 0/3/6/−4 rad/s presets.
- CSV power is the sum of absolute wheel mechanical powers. Force and yaw
  saturation report their separate shared-module limits. Slope compensation
  columns describe requested compensation before actuator limiting.
- Full CAD meshes exceeding MuJoCo's 200,000-face STL limit are converted to OBJ
  by the native generator, preserving every vertex and triangle.

## Verification coverage

The CTest suite exercises model generation/loading, persistent task scheduling,
real Gimbal closed-loop control, CAD patrol, translation and braking, fixed and
variable rotor slope drift, full reset with power limiting on/off, ideal playback,
invalid arguments, all movement profiles, full CAD meshes, slope toggle, runtime
Pitch limits, rotor acceleration, contact spatial-reference invariance, half-step
convergence and PNG/video generation.

`gui_test` uses XTest against the real GLFW window. It verifies hold/release,
pause-time invariance, reset and focus suppression through visible window
telemetry, panel rendering, scrolling/resizing, mode keys, clean exit and the
36-column CSV. It selects the child process's window by PID and reaps it even
when an assertion fails. Screenshots are actual framebuffer captures.

Firmware host regression: **116/119 pass**. `unified_ai`, `fold`, and `nav_motion`
fail identically on the original control revisions, as reproduced in a separate
baseline build (`firmware-baseline-tests.log`). They are existing CMD arbitration
expectations, not introduced by these changes. This is recorded as a known
baseline exception, not counted as three passes. Firmware `sentry` generation,
member-order lint, deterministic package checks and ARM build are separately
verified; raw logs are included.

## Installation validation

The runtime directory is `dist/sentry-linux`. It includes assets, config, module
hashes, source-state metadata, ffmpeg, non-system shared libraries and license
notices. The launcher uses paths relative to itself; the executable's installed
RUNPATH is `$ORIGIN/../lib`. Host glibc/kernel and graphics drivers are external.
The package is for the tested Linux ABI, not arbitrary Linux distributions.

A copy at `/tmp/sentry-relocation-20261209/Sentry Install` is exercised using a
clean environment and no DISPLAY for numeric batch, model regeneration, full
mesh loading, CSV, slope checks, PNG and MP4. `strace` records process/file access;
the numeric run must not access the source project, firmware/CAD checkout, or
Python. A real window is also tested from this relocated copy. Video inspection
uses ffprobe to verify dimensions/frame count/duration.

Current numerical results, performance, final clean rebuild and deletion gate
are appended after completing the final verification below.

## Final gate measurements

- Native CTest: **26/26 passed**; local firmware-source mode: **26/26 passed**.
  Actual control file manifests match byte for byte after removing obsolete
  snapshot test files through the explicit refresh path.
- Relocated 13°/10 s fixed rotor: net X **−0.02327 m**, fitted velocity
  **−0.00239579 m/s**. Variable seed 1: net X **−0.02472 m**, fitted velocity
  **−0.00257829 m/s**. Both retain the 0.04 m and 0.004 m/s bounds.
- Source desktop benchmark, NVIDIA RTX 4060 Laptop GPU: collapsed **61.90 FPS**,
  expanded **61.89 FPS**, 1440×900, 1×. Relocated: **62.04 / 62.01 FPS**.
  Xvfb/llvmpipe input tests pass; its software renderer is around 29 FPS with
  panels open and is not the measured hardware desktop performance target.
- Native numerical throughput is around **5× real time**; the traced relocated
  fixed-rotor run measured **4.07×** with tracing overhead, the untraced variable
  run **5.24×**. Hardware-dependent figures, not performance guarantees.
- PNG and MP4: **800×600**, **9 frames**, **0.300 s**. The EGL software backend
  reports a MuJoCo context warning (0x502), but both framebuffer images and
  ffprobe-verified video are valid. Numeric headless execution does not create
  a graphics context.
- Fresh process runs with seed 17 produce identical CSV bytes. Missing ffmpeg
  is caught as an output error (exit **1**), with child/pipe cleanup.
- Old project Python files are listed in `removed-python-files.txt`; the old
  generated MJCF and Python bytecode/contact cache are also removed. Upstream
  dependencies' auxiliary scripts are not part of the simulator build/test or
  runtime and are not alternate implementations of this project.

The clean source build, CTest, package reinstallation and relocated smoke test
are recorded in `clean-*.log`; post-review regression results are in
`review-tests.log` (26 tests) and `local-tests.log`. The three pre-existing firmware host
failures remain explicitly listed above; no test was relabelled or skipped to
produce a pass count.

## Review follow-up

The two independent review axes and their fixes are recorded in code-review.md.
Vector input shaping uses the original acceleration/deceleration magnitude;
scripted GUI movement samples at 1 kHz; camera follow retains pan/orbit offsets;
XML terrain metadata prevents stale geometry. The production slope-allocation
warning was withdrawn after its hash matched the captured dirty baseline.

Final firmware package versions: Gimbal f484b836b21339f49989a96ee92acb23d9c51fa6,
Chassis fa965d1c53ff2f8ef04f9312a32d21482cc096db,
PowerControl 068363ef31dd8f7ab4356f8990a803c1e3c46727.
The firmware workspace is left with its existing user changes and the required
shared-source integration changes; it is not committed wholesale because that
would absorb unrelated user edits. The complete reviewed simulator and source
snapshot are committed in this repository.
