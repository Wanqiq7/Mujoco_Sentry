#!/usr/bin/env bash
# Local offline controls. First build the normal simulator including its
# sentry-tunnel-contact-check target. No install or navigation process needed.
set -euo pipefail
cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../.."
sdk=${MUJOCO_ROOT:-$HOME/.local/opt/mujoco-4.1.0}
python=${MUJOCO_PYTHON:-$HOME/.local/opt/mujoco-lidar-venv/bin/python}
mkdir -p output
case "${1:-}" in
    "") issue=04 ;;
    --suspension-regression) issue=05 ;;
    *) echo "usage: $0 [--suspension-regression]" >&2; exit 2 ;;
esac
out=$(mktemp -d "$PWD/output/clearance-$issue-XXXXXXXX")
printf '%s\n' "$out"
c++ -std=c++20 -O2 -Ibuild/generated -Inative/app -Inative/simulation -I"$sdk/include" \
    tests/navigation/tunnel_clearance_probe.cpp \
    build/CMakeFiles/sentry-tunnel-contact-check.dir/native/app/app.cpp.o \
    -Lbuild -lsentry_session -lsentry_gamepad -lsentry_model \
    -L"$sdk/lib" -lmujoco -Wl,-rpath,"$sdk/lib" -ltinyxml2 -lyaml-cpp \
    build/libxr/libxr.a -lsentry_runtime -lpthread -lfirmware_prbs -lSDL2 \
    -Wl,--wrap=pthread_create -Wl,--wrap=clock_nanosleep -Wl,--wrap=syscall -o "$out/probe"
sha256sum "$out/probe" assets/worlds/rmuc-2026/rmuc_2026_collision.obj \
    config/simulation.yaml build/libsentry_session.a > "$out/versions.sha256"

if [[ "$issue" == 05 ]]; then
    sha256sum assets/scene-template.xml ros/sentry_sim_runtime/passage_control.py \
        assets/worlds/rmuc-2026/world.yaml >> "$out/versions.sha256"
    exec python3 tests/navigation/tunnel_suspension_regression.py "$out" "$python"
fi

run_control() {
    local dir="$out/$1"
    mkdir "$dir"
    SENTRY_CONTACT_DIR="$dir" "$out/probe" "$2" "$3" --assets "$PWD/assets" \
        --config "$PWD/config/simulation.yaml" --scene rmuc-2026 --xml "$dir/sentry.xml" \
        --headless --rebuild-xml --no-lidar --spawn-x "$4" --spawn-y "$5" \
        --spawn-z "$6" --spawn-yaw "$7" > "$dir/poses.txt"
    "$python" tests/navigation/tunnel_clearance.py "$dir" "$8" > "$dir/result.json"
}

for wheel in current historical; do
    for speed in 1.5 .8; do
        run_control "$wheel-$speed" "$wheel" "$speed" 12.5 13.41 0 1.5707963267948966 home_left
    done
done
run_control home-reverse current -1.5 14.5 13.41 .09 -1.5707963267948966 home_left
run_control lower-forward current -1.5 16.66 1.48 0 -1.5707963267948966 lower_right
run_control lower-reverse current 1.5 14.66 1.48 .09 1.5707963267948966 lower_right
