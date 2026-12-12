#!/usr/bin/env bash
set -eo pipefail

usage() {
    cat <<'EOF'
Usage: ./build.bash [--clean | --help]

Build incrementally in build/ and install the simulator and ROS integration to dist/sentry/.
  --clean  Reset the CMake cache and rebuild all targets. Keep installed user settings.

Environment overrides:
  BUILD_JOBS        Parallel build jobs (default: 4).
  BUILD_TYPE        CMake build type (default: Release).
  PLDX_SOURCE_DIR   Firmware checkout (default: $HOME/Sentry/PLDX_Template_mc02).
  MUJOCO_ROOT       MuJoCo SDK (default: $HOME/.local/opt/mujoco-4.1.0).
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
    ''|--clean) ;;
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
firmware_dir=${PLDX_SOURCE_DIR:-"$HOME/Sentry/PLDX_Template_mc02"}
mujoco_dir=${MUJOCO_ROOT:-"$HOME/.local/opt/mujoco-4.1.0"}

[[ "$build_jobs" =~ ^[1-9][0-9]*$ ]] || fail 'BUILD_JOBS must be a positive integer.'
[[ -r "$firmware_dir/User/RobotConfig/sentry.yaml" ]] || fail "Firmware config not found under $firmware_dir; set PLDX_SOURCE_DIR."
[[ -r "$mujoco_dir/include/mujoco/mujoco.h" ]] || fail "MuJoCo SDK not found under $mujoco_dir; set MUJOCO_ROOT."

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
    -DPython3_EXECUTABLE=/usr/bin/python3
    "-DPLDX_SOURCE_DIR=$(realpath -- "$firmware_dir")"
    "-DMUJOCO_ROOT=$(realpath -- "$mujoco_dir")"
)
if command -v ccache >/dev/null 2>&1; then
    cmake_args+=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi

# Never follow an output directory into another checkout during clean/install.
for path in "$build_dir" "$workspace_dir/dist" "$install_dir"; do
    [[ ! -L "$path" ]] || fail "Refusing symlinked output directory: $path"
done
for path in "$build_dir" "$install_dir"; do
    [[ -d "$path" ]] || continue
    link=$(find "$path" -type l -xtype d -print -quit)
    [[ -z "$link" ]] || fail "Refusing symlinked output directory: $link"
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
printf '[build] Ready: %s/bin/sentry-sim\n' "$install_dir"
