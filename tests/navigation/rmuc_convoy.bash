#!/usr/bin/env bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
case "${1:-all}" in
    all|sw|ne|nw) scenario=${1:-all} ;;
    *) echo "Usage: $0 [all|sw|ne|nw] [--gui] [--output DIR] [--rate RATE]" >&2; exit 2 ;;
esac
if [ "$#" -gt 0 ]; then shift; fi
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_DISCOVERY_SERVER CYCLONEDDS_URI FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE SENTRY_CONVOY_VIEW
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-84} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export NAVIGATION_PREFIX=${NAVIGATION_PREFIX:-$HOME/Sentry/navi_minco_bit_jazzy/install}
export PYTHONDONTWRITEBYTECODE=1
source /opt/ros/jazzy/setup.bash
source "$NAVIGATION_PREFIX/setup.bash"
export SENTRY_ROS_CONFIGURED=1 SENTRY_RMUC_AVOIDANCE=full SENTRY_RMUC_START_SIDE=left
export SENTRY_RMUC_TRAFFIC=convoy
if [[ "$scenario" == ne ]]; then
    export SENTRY_RMUC_START_SIDE=right SENTRY_RMUC_TRAFFIC=convoy-ne
elif [[ "$scenario" == nw ]]; then
    export SENTRY_RMUC_TRAFFIC=convoy-nw
fi
for argument in "$@"; do
    if [[ "$argument" == --gui ]]; then
        export SENTRY_CONVOY_VIEW=1
    fi
done
exec python3 "$here/convoy/run.py" "$scenario" "$@"
