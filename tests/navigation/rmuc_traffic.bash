#!/usr/bin/env bash
set -eo pipefail
root=$(dirname "$(dirname "$(dirname "$(realpath "$0")")")")
export PYTHONDONTWRITEBYTECODE=1
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-84} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export NAVIGATION_PREFIX=${NAVIGATION_PREFIX:-$HOME/Sentry/navi_minco_bit_jazzy/install}
source /opt/ros/jazzy/setup.bash
source "$NAVIGATION_PREFIX/setup.bash"
export SENTRY_ROS_CONFIGURED=1 SENTRY_RMUC_AVOIDANCE=full SENTRY_RMUC_START_SIDE=left
case "$1" in
    park|moving|oncoming) export SENTRY_RMUC_TRAFFIC="$1" ;;
    empty) unset SENTRY_RMUC_TRAFFIC ;;
    *) echo "Usage: $0 moving|park|empty|oncoming OUTPUT_PARENT" >&2; exit 2 ;;
esac
out=$(mktemp -d "$(realpath "$2")/$1-XXXXXXXX")
echo "$out"
export ROS_LOG_DIR="$out/ros-log" ROS_HOME="$out/ros-home" SENTRY_CONTACT_DIR="$out"
exec python3 "$root/tests/navigation/rmuc_traffic.py" "$out" "$root/run.bash" \
    --launch-config "$root/tests/navigation/traffic-launch.yaml" --scene rmuc-2026 --phase full \
    --headless --no-gamepad --lidar --lidar-backend warp --full-mesh \
    --spawn-x 4.6 --spawn-y 5.45 --spawn-z 0.096 --spawn-yaw 0 \
    --duration "${RMUC_DURATION:-34}" --rate 0.75 --output "$out"
