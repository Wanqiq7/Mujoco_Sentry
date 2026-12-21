#!/usr/bin/env bash
# Only ever called on the study's private planner copy.
set -eo pipefail
planner=$(realpath "$1")
nav=${NAVIGATION_ROOT:-"$HOME/Sentry/navi_minco_bit_jazzy"}
here=$(dirname "$(realpath "$0")")
source_dir="$nav/src/perception/rog_map/src/rog_map"
if [[ -f "$source_dir/field_coordinates.hpp" ]] &&
    grep -qF 'include "field_coordinates.hpp"' "$source_dir/field_layer.cpp" &&
    grep -qF 'include "field_coordinates.hpp"' "$source_dir/query_adapter.cpp"; then
    # Native cell-centred sampling is active with or without --center. Test
    # the actual linked implementation and keep the study marker accurate.
    echo "Testing native cell-centred ROGMap"
elif [[ $# -eq 1 || ${2:-} == --center ]]; then
    mkdir "$planner/src/rog_map"
    for file in field_layer query_adapter; do
        cp "$source_dir/$file.cpp" "$planner/src/rog_map/"
    done
    patch --batch --fuzz=0 -d "$planner" -p1 <"$here/center.patch"
    cat >>"$planner/CMakeLists.txt" <<'CMAKE'

target_sources(${library_name} PRIVATE src/rog_map/query_adapter.cpp src/rog_map/field_layer.cpp)
CMAKE
else
    exit 0
fi
cp "$here/test_field_centres.cpp" "$planner/test/"
cat >>"$planner/CMakeLists.txt" <<'CMAKE'

if(BUILD_TESTING)
  ament_add_gtest(test_field_centres test/test_field_centres.cpp)
  target_link_libraries(test_field_centres ${library_name})
endif()
CMAKE
sed -i '/\[SMAC 2D\] route_model=/a\  RCLCPP_INFO(node_->get_logger(), "Route study: cell-centred ESDF");' "$planner/src/smac_search/smac_planner_2d_simple.cpp"
