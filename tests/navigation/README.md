# Navigation migration checks

Run from the simulator checkout after `./build.bash`. These tests are not runtime dependencies. Each run uses a **new** output path. Use the selected navigation workspace for both `NAVIGATION_ROOT` (source checkout) and `NAVIGATION_PREFIX` (its `install`). The command probe additionally needs the firmware checkout selected by `PLDX_SOURCE_DIR`. It deliberately tests the current, pre-migration adapter; it is not a replacement for the deployed bridge.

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

Use a fresh shell, an unused nonzero `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, no peers or discovery server and no attached hardware graph. Source Jazzy. Run **one** probe at a time:

- Source the navigation installation built with tests and run `python3 tests/navigation/frames.py`. It only invokes the injected `chassis_command_capture` executable, never the device executable.
- For the sensor bridge, instead source a prefix containing only the `livox_ros_driver2` and `ros_interfaces` message packages. Run `python3 tests/navigation/bridge.py dist/sentry/bin/sentry-sim "$MESSAGE_PREFIX" "$out/bridge"`. This checks subscriptions and a complete reset on `--scene slalom --phase bridge`. The native publisher supplies raw joint and mount feedback. This phase deliberately does not run the legacy posture or navigation policy. The old full-stack tests still require their original dependencies.

## Standalone course rebuild

The **private** RMUC v1 input directory contains `rmuc_2026.stl` (already in metres), `map.yaml`, `rmuc_2026.pgm`, `map.pcd`, and the selected MuJoCo `world.yaml`, not the legacy multi-world registry. `manifest.yaml` must specify `format: rmuc-2026-v1`, `units: metres` and `revision` identifying the source and local overrides. Keep the license and original conversion notes with the bundle; the STL has no inferred redistribution rights. Do not commit the bundle. Its file identities are checked against the surveyed set before conversion. The installed converter accepts the directory directly and refuses an existing destination.

```bash
dist/sentry/bin/sentry-convert-rmuc "$PRIVATE_BUNDLE" "$out/rebuilt"
python3 tests/navigation/rmuc.py dist/sentry "$PRIVATE_BUNDLE"
```
