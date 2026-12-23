#!/usr/bin/env bash
set -eo pipefail

usage() {
    cat <<'EOF'
Usage: ./build.bash [--clean | --full-firmware | --help]

Build incrementally in build/ and install the simulator and ROS integration to dist/sentry/.
  --clean  Reset the CMake cache and rebuild all targets. Keep installed user settings.
  --full-firmware  Build and test the complete generated application with the headless
                   virtual MC02 runtime in build-full/ (no ROS dependency).

Environment overrides:
  BUILD_JOBS        Parallel build jobs (default: 4).
  BUILD_TYPE        CMake build type (default: Release).
  Firmware source is fixed at firmware/.
  MUJOCO_ROOT       MuJoCo SDK (default: $HOME/.local/opt/mujoco-4.1.0).
  SENTRY_MID360_GPU Build the native Warp scanner (ON by default, OFF for CPU only).
  MID360_PYTHON     Build-time Warp interpreter (default: $HOME/.local/opt/mujoco-lidar-venv/bin/python).
  ROS_SETUP         ROS Jazzy setup file (default: /opt/ros/jazzy/setup.bash).
  NAVIGATION_PREFIX Navigation install (default: $HOME/Sentry/navi_minco_bit_jazzy/install).
EOF
}

fail() {
    printf '[build] %s\n' "$*" >&2
    exit 1
}

if (( $# > 1 )); then
    usage >&2
    exit 2
fi

case "${1-}" in
    ''|--clean|--full-firmware) ;;
    -h|--help)
        usage
        exit 0
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac

workspace_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
build_dir="$workspace_dir/build"
install_dir="$workspace_dir/dist/sentry"
build_jobs=${BUILD_JOBS:-4}
build_type=${BUILD_TYPE:-Release}
firmware_dir="$workspace_dir/firmware"
mujoco_dir=${MUJOCO_ROOT:-"$HOME/.local/opt/mujoco-4.1.0"}

[[ "$build_jobs" =~ ^[1-9][0-9]*$ ]] || fail 'BUILD_JOBS must be a positive integer.'
[[ -d "$firmware_dir" ]] || fail "Firmware directory not found: $firmware_dir; run ./scripts/restore-firmware.bash."
[[ -r "$mujoco_dir/include/mujoco/mujoco.h" ]] || fail "MuJoCo SDK not found under $mujoco_dir; set MUJOCO_ROOT."

if [[ "${1-}" == --full-firmware ]]; then
    cmake -S "$workspace_dir/native/full" -B "$workspace_dir/build-full" \
        "-DMUJOCO_ROOT=$mujoco_dir" \
        "-DCMAKE_BUILD_TYPE=$build_type"
    cmake --build "$workspace_dir/build-full" --parallel "$build_jobs"
    ctest --test-dir "$workspace_dir/build-full" --output-on-failure
    cmake --install "$workspace_dir/build-full" --prefix "$workspace_dir/dist/full-firmware"
    exit 0
fi

ros_setup=${ROS_SETUP:-/opt/ros/jazzy/setup.bash}
navigation_prefix=${NAVIGATION_PREFIX:-"$HOME/Sentry/navi_minco_bit_jazzy/install"}
navigation_setup="$navigation_prefix/local_setup.bash"
[[ -r "$ros_setup" ]] || fail "ROS setup not found: $ros_setup; set ROS_SETUP."
[[ -r "$navigation_setup" ]] || fail "Navigation setup not found: $navigation_setup; build the navigation workspace first or set NAVIGATION_PREFIX."
source "$ros_setup"
[[ "${ROS_DISTRO:-}" == jazzy ]] || fail 'The build requires ROS 2 Jazzy.'
source "$navigation_setup"

set -u
for tool in cmake ninja; do
    command -v "$tool" >/dev/null 2>&1 || fail "Required tool not found: $tool."
done

cmake_args=(
    "-DCMAKE_BUILD_TYPE=$build_type"
    -DSENTRY_WITH_ROS=ON
    "-DSENTRY_MID360_GPU=${SENTRY_MID360_GPU:-ON}"
    "-DMID360_PYTHON=${MID360_PYTHON:-$HOME/.local/opt/mujoco-lidar-venv/bin/python}"
    -DPython3_EXECUTABLE=/usr/bin/python3
    "-DMUJOCO_ROOT=$(realpath -- "$mujoco_dir")"
)
if command -v ccache >/dev/null 2>&1; then
    cmake_args+=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi

# Output links may only alias a neighbouring file (e.g. installed library sonames).
for path in "$build_dir" "$workspace_dir/dist" "$install_dir"; do
    [[ ! -L "$path" ]] || fail "Refusing symlinked output directory: $path"
done
for path in "$build_dir" "$install_dir"; do
    [[ -d "$path" ]] || continue
    link=$(find "$path" -type l \( ! -xtype f -o -lname '*/*' \) -print -quit)
    [[ -z "$link" ]] || fail "Unsafe build or installation symlink: $link"
done

build_args=(--parallel "$build_jobs")
if [[ ${1-} == --clean ]]; then
    if [[ -f "$build_dir/CMakeCache.txt" ]]; then
        grep -Fxq "CMAKE_HOME_DIRECTORY:INTERNAL=$workspace_dir" "$build_dir/CMakeCache.txt" ||
            fail "Not a CMake build tree for this project: $build_dir"
        # CMake 3.22 lacks --fresh. Let Ninja clean target outputs, not the whole directory.
        rm -f -- "$build_dir/CMakeCache.txt"
        rm -rf -- "$build_dir/CMakeFiles"
    fi
    build_args+=(--clean-first)
fi

printf '[build] Configure (%s): %s\n' "$build_type" "$build_dir"
cmake -S "$workspace_dir" -B "$build_dir" -G Ninja "${cmake_args[@]}"
printf '[build] Build with %s parallel jobs\n' "$build_jobs"
cmake --build "$build_dir" "${build_args[@]}"
# Remove obsolete outputs left by older builds without clearing the installation.
rm -f -- "$build_dir/generated/firmware_provenance.hpp" \
    {"$build_dir","$install_dir/share/sentry/provenance"}/{control-sources.sha256,source-state.txt}
printf '[build] Install to %s\n' "$install_dir"
cmake --install "$build_dir" --prefix "$install_dir"
# Both navigation profiles now load the installed MINCO planner.
rm -f -- {"$build_dir","$install_dir/lib"}/rmuc-route/{libminco_planner.so,base.sha256}
# Retired stateless RViz workaround; navigation_control owns goals and state.
rm -f -- "$install_dir/share/sentry/ros/rviz_goal_bridge.py"
printf '[build] Ready: %s/bin/sentry-sim\n' "$install_dir"
