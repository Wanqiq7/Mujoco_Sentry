#!/usr/bin/env bash
# Use a fresh source copy. Never install into the shared ROS workspace.
set -eo pipefail
if [[ $# != 1 && ( $# != 2 || $2 != --center ) ]]; then
    echo "usage: build.bash NEW_DIRECTORY [--center]" >&2
    exit 2
fi
study=$(realpath "$1")
here=$(dirname "$(realpath "$0")")
nav=${NAVIGATION_ROOT:-"$HOME/Sentry/navi_minco_bit_jazzy"}
source /opt/ros/jazzy/setup.bash
source "$nav/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-108}
unset ROS_DISCOVERY_SERVER ROS_STATIC_PEERS
mkdir -p "$study"
mkdir "$study/planner"
cp -a "$nav/src/navigation/minco_planner/." "$study/planner/"
# New navigation checkouts ship both cost models and their regression tests.
# Older checkouts still need the original two patches in the private copy.
if [[ -f "$study/planner/include/smac_search/passage_time.hpp" ]]; then
    echo "Testing native SMAC route models"
else
    for change in continuous time; do
        patch --batch --fuzz=0 -d "$study/planner" -p1 <"$here/$change.patch"
    done
    cp "$here/test_route_cost.cpp" "$study/planner/test/"
    sed -i '/ament_add_gtest(test_static_prior_costmap/i\  ament_add_gtest(test_route_cost test/test_route_cost.cpp)\n  target_link_libraries(test_route_cost ${library_name})' "$study/planner/CMakeLists.txt"
fi
if ! grep -qF 'A* search stamps enabled' "$study/planner/src/minco_core/visualizer.cpp"; then
    patch --batch --fuzz=0 -d "$study/planner" -p1 <"$here/search_stamp.patch"
fi
bash "$here/center.bash" "$study/planner" "${2:-}"
cmake -S "$study/planner" -B "$study/build" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build "$study/build" -j2
# The sourced overlay otherwise resolves the original shared library before RUNPATH.
export LD_LIBRARY_PATH="$study/build:${LD_LIBRARY_PATH:-}"
ldd "$study/build/test_route_cost" | grep -F "libminco_planner.so => $study/build/libminco_planner.so "
ctest --test-dir "$study/build" --output-on-failure
