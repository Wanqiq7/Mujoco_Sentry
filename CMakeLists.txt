cmake_minimum_required(VERSION 3.22)
project(sentry_mujoco VERSION 1.0 LANGUAGES C CXX ASM)
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(firmware_root "${CMAKE_CURRENT_SOURCE_DIR}/firmware")
if(NOT EXISTS "${firmware_root}/User/RobotConfig/sentry.yaml")
  message(FATAL_ERROR "Missing firmware/. Restore the firmware working tree before building.")
endif()
message(STATUS "Firmware: ${firmware_root}")
set(MUJOCO_ROOT "$ENV{HOME}/.local/opt/mujoco-4.1.0" CACHE PATH "Standalone MuJoCo C SDK")
find_path(MUJOCO_INCLUDE mujoco/mujoco.h HINTS "${MUJOCO_ROOT}/include" REQUIRED)
find_library(MUJOCO_LIBRARY NAMES mujoco libmujoco.so.4.1.0 HINTS "${MUJOCO_ROOT}/lib" REQUIRED)
add_library(mujoco_sdk SHARED IMPORTED)
set_target_properties(mujoco_sdk PROPERTIES IMPORTED_LOCATION "${MUJOCO_LIBRARY}" INTERFACE_INCLUDE_DIRECTORIES "${MUJOCO_INCLUDE}")
find_package(tinyxml2 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(SDL2 CONFIG REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_subdirectory(native/full)
add_library(firmware_modules INTERFACE)
target_link_libraries(firmware_modules INTERFACE xr)
add_library(sentry_model native/simulation/model.cpp native/full/model_additions.cpp)
target_include_directories(sentry_model PUBLIC native/simulation)
target_link_libraries(sentry_model PUBLIC mujoco_sdk tinyxml2::tinyxml2)
target_compile_options(sentry_model PRIVATE -Wall -Wextra -Wpedantic)
add_library(sentry_gamepad native/simulation/gamepad.cpp native/simulation/sdl_gamepad.cpp)
target_link_libraries(sentry_gamepad PRIVATE SDL2::SDL2 firmware_modules)
target_include_directories(sentry_gamepad PUBLIC native/simulation)
add_library(sentry_session
  native/full/session.cpp
  native/simulation/omni_contact.cpp
  native/simulation/lidar.cpp
  native/simulation/lidar_warp.cpp
  native/simulation/static_scene.cpp)
target_include_directories(sentry_session PRIVATE native/full)
target_link_libraries(sentry_session PUBLIC full_plant sentry_host_wire sentry_model yaml-cpp)
add_dependencies(sentry_session sentry-firmware)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory(third_party/glfw EXCLUDE_FROM_ALL)
find_package(OpenGL REQUIRED COMPONENTS OpenGL EGL)
find_package(PNG REQUIRED)
add_executable(sentry-sim native/app/main.cpp native/app/app.cpp native/app/viewer.cpp)
target_link_libraries(sentry-sim PRIVATE sentry_session sentry_gamepad glfw OpenGL::GL OpenGL::EGL PNG::PNG)
enable_testing()
add_test(NAME gimbal-calibration-consistency COMMAND "${Python3_EXECUTABLE}"
  "${firmware_root}/tools/tests/gimbal_autoaim/test_config.py"
  --simulation-root "${PROJECT_SOURCE_DIR}")
add_executable(sentry-sensor-step-check tests/sensor_step_test.cpp native/app/app.cpp)
target_include_directories(sentry-sensor-step-check PRIVATE native/app)
target_link_libraries(sentry-sensor-step-check PRIVATE sentry_session sentry_gamepad)
foreach(scene IN ITEMS flat template rmuc-2026)
  add_test(NAME sensor-step-${scene} COMMAND sentry-sensor-step-check
    --assets "${PROJECT_SOURCE_DIR}/assets" --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml"
    --scene ${scene} --xml "${CMAKE_CURRENT_BINARY_DIR}/sensor-step-${scene}.xml"
    --rebuild-xml --no-lidar --headless)
endforeach()
add_executable(sentry-full-session-check tests/full_session_test.cpp native/app/app.cpp)
add_executable(sentry-full-startup-check tests/full_startup_test.cpp native/app/app.cpp)
add_executable(sentry-full-input-probe tests/full_input_probe.cpp)
target_include_directories(sentry-full-input-probe PRIVATE native/full)
add_dependencies(sentry-full-startup-check sentry-full-input-probe)
target_include_directories(sentry-full-startup-check PRIVATE native/app)
target_link_libraries(sentry-full-startup-check PRIVATE sentry_session sentry_gamepad)
foreach(scene IN ITEMS flat rmuc-2026)
  add_test(NAME full-startup-${scene} COMMAND sentry-full-startup-check
    --assets "${PROJECT_SOURCE_DIR}/assets" --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml"
    --scene ${scene} --xml "${CMAKE_CURRENT_BINARY_DIR}/full-startup-${scene}.xml"
    --rebuild-xml --no-lidar --headless)
endforeach()
target_include_directories(sentry-full-session-check PRIVATE native/app)
target_link_libraries(sentry-full-session-check PRIVATE sentry_session sentry_gamepad)
add_test(NAME full-session-host-uart COMMAND sentry-full-session-check
  --assets "${PROJECT_SOURCE_DIR}/assets" --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml"
  --scene flat --xml "${CMAKE_CURRENT_BINARY_DIR}/full-session-check.xml"
  --rebuild-xml --no-lidar --headless)
add_executable(sentry-launch native/app/launch.cpp)
target_link_libraries(sentry-launch PRIVATE yaml-cpp)
set_target_properties(sentry-launch PROPERTIES
  OUTPUT_NAME sentry-sim
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/launcher"
  INSTALL_RPATH "$ORIGIN/../lib")
find_package(X11 REQUIRED)
target_link_libraries(sentry-sim PRIVATE X11::X11)
option(SENTRY_WITH_ROS "Build the optional ROS 2 Jazzy integration" OFF)
if(SENTRY_WITH_ROS)
  if(NOT "$ENV{ROS_DISTRO}" STREQUAL "jazzy")
    message(FATAL_ERROR "SENTRY_WITH_ROS requires a sourced ROS 2 Jazzy environment")
  endif()
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(rclcpp_action REQUIRED)
  find_package(rclcpp_components REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(nlohmann_json REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(livox_ros_driver2 REQUIRED)
  find_package(ros_interfaces REQUIRED)
  find_package(rviz_common REQUIRED)
  find_package(rviz_rendering REQUIRED)
  find_package(rviz_default_plugins REQUIRED)
  find_package(pluginlib REQUIRED)
  find_package(Qt5 REQUIRED COMPONENTS Widgets Test)
  add_library(sentry_rviz_plugins SHARED native/rviz/navigation.cpp)
  target_link_libraries(sentry_rviz_plugins PRIVATE Qt5::Widgets)
  ament_target_dependencies(sentry_rviz_plugins PUBLIC rclcpp geometry_msgs std_msgs
    rviz_common rviz_default_plugins pluginlib)
  target_compile_options(sentry_rviz_plugins PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(sentry_rviz_plugins PROPERTIES INSTALL_RPATH "$ORIGIN")
  add_executable(sentry-rviz-check EXCLUDE_FROM_ALL tests/navigation/rviz_panel.cpp)
  target_link_libraries(sentry-rviz-check PRIVATE Qt5::Widgets Qt5::Test)
  ament_target_dependencies(sentry-rviz-check PUBLIC rclcpp geometry_msgs std_msgs rviz_common rviz_rendering)
  install(TARGETS sentry_rviz_plugins LIBRARY DESTINATION lib)
  install(FILES native/rviz/plugins.xml native/rviz/package.xml DESTINATION share/sentry_rviz_plugins)
  install(FILES native/rviz/package_index DESTINATION share/ament_index/resource_index/packages
    RENAME sentry_rviz_plugins)
  install(FILES native/rviz/plugin_index DESTINATION share/ament_index/resource_index/rviz_common__pluginlib__plugin
    RENAME sentry_rviz_plugins)
  add_executable(sentry-patrol-start-check tests/patrol_start_test.cpp)
  target_include_directories(sentry-patrol-start-check PRIVATE native/ros)
  ament_target_dependencies(sentry-patrol-start-check PUBLIC geometry_msgs)
  add_test(NAME patrol-start COMMAND sentry-patrol-start-check)

  add_executable(sentry-ros
    native/ros/ros_main.cpp
    native/ros/ros_sensors.cpp
    native/ros/ros_view.cpp
    native/app/app.cpp)
  target_include_directories(sentry-ros PRIVATE native/app)
  target_link_libraries(sentry-ros PRIVATE sentry_session sentry_gamepad glfw OpenGL::GL)
  ament_target_dependencies(sentry-ros PUBLIC rclcpp nav_msgs rosgraph_msgs geometry_msgs std_msgs sensor_msgs livox_ros_driver2 ros_interfaces)
  target_compile_options(sentry-ros PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(sentry-ros PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
  add_executable(simulation_container native/ros/simulation_container.cpp)
  ament_target_dependencies(simulation_container PUBLIC rclcpp rclcpp_components)
  target_compile_options(simulation_container PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(simulation_container PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
  add_executable(sentry-tunnel-navigation native/ros/tunnel_navigation.cpp)
  ament_target_dependencies(sentry-tunnel-navigation PUBLIC rclcpp rclcpp_action nav_msgs
    geometry_msgs std_msgs tf2 tf2_ros ros_interfaces)
  target_link_libraries(sentry-tunnel-navigation PRIVATE nlohmann_json::nlohmann_json)
  target_compile_options(sentry-tunnel-navigation PRIVATE -Wall -Wextra -Wpedantic)
  set_target_properties(sentry-tunnel-navigation PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
  install(TARGETS sentry-ros simulation_container sentry-tunnel-navigation RUNTIME DESTINATION libexec)
  install(PROGRAMS scripts/sentry-ros-launch DESTINATION libexec)
  install(DIRECTORY ros/ DESTINATION share/sentry/ros PATTERN "__pycache__" EXCLUDE)
  # A binary-only navigation install can still build and run the baseline.
  get_filename_component(nav_root "${SENTRY_NAVIGATION_PREFIX}" DIRECTORY)
  set(planner_src "${nav_root}/src/navigation/minco_planner")
  set(rog_src "${nav_root}/src/perception/rog_map")
  if(SENTRY_NAVIGATION_PREFIX STREQUAL "${nav_root}/install" AND
     EXISTS "${planner_src}/CMakeLists.txt" AND EXISTS "${rog_src}/src/rog_map/field_layer.cpp")
    set(route_dir "${CMAKE_CURRENT_BINARY_DIR}/rmuc-route")
    set(study "${CMAKE_CURRENT_SOURCE_DIR}/tests/navigation/route_study")
    file(GLOB_RECURSE route_inputs CONFIGURE_DEPENDS
      "${planner_src}/src/*" "${planner_src}/include/*" "${planner_src}/test/*"
      "${rog_src}/include/*" "${study}/*.patch")
    set(route_outputs "${route_dir}/libminco_planner.so" "${route_dir}/base.sha256"
      "${route_dir}/tunnel_navigation_time.py")
    add_custom_command(OUTPUT ${route_outputs}
      COMMAND bash "${CMAKE_CURRENT_SOURCE_DIR}/scripts/build-rmuc-route.bash" "${route_dir}" "${nav_root}"
      DEPENDS scripts/build-rmuc-route.bash ros/sentry_sim_runtime/tunnel_navigation.py
        "${study}/build.bash" "${study}/center.bash" "${study}/test_route_cost.cpp"
        "${study}/test_field_centres.cpp" "${planner_src}/CMakeLists.txt" ${route_inputs}
        "${rog_src}/src/rog_map/field_layer.cpp" "${rog_src}/src/rog_map/query_adapter.cpp"
        "${SENTRY_NAVIGATION_PREFIX}/rog_map/lib/librog_map.a"
        "${SENTRY_NAVIGATION_PREFIX}/minco_planner/lib/libminco_planner.so"
      VERBATIM)
    add_custom_target(rmuc-route ALL DEPENDS ${route_outputs})
    install(FILES "${route_dir}/libminco_planner.so" "${route_dir}/base.sha256" DESTINATION lib/rmuc-route)
    install(FILES "${route_dir}/tunnel_navigation_time.py" DESTINATION share/sentry/ros/sentry_sim_runtime)
  else()
    message(STATUS "No navigation source checkout. Building without the RMUC tunnel experiment.")
  endif()
  install(FILES scripts/ros-readme.md DESTINATION share/sentry RENAME ROS.md)
endif()
find_program(FFMPEG_EXECUTABLE ffmpeg REQUIRED)
set_target_properties(sentry-sim PROPERTIES INSTALL_RPATH "$ORIGIN/../lib")
install(FILES third_party/SOURCES.md DESTINATION share/sentry/provenance)
install(FILES scripts/deployment.md DESTINATION . RENAME DEPLOYMENT.md)
install(TARGETS sentry-sim sentry-firmware RUNTIME DESTINATION libexec)
install(TARGETS sentry-launch RUNTIME DESTINATION bin)
install(PROGRAMS scripts/sentry-standalone DESTINATION libexec)
install(FILES scripts/rmuc_pcd.py DESTINATION bin)
set(rmuc_dir "${PROJECT_SOURCE_DIR}/assets/worlds/rmuc-2026")
add_custom_command(OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/rmuc-map.checked"
  COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/scripts/rmuc_pcd.py" --check "${rmuc_dir}"
  COMMAND "${CMAKE_COMMAND}" -E touch "${CMAKE_CURRENT_BINARY_DIR}/rmuc-map.checked"
  DEPENDS scripts/rmuc_pcd.py "${rmuc_dir}/SOURCE" "${rmuc_dir}/map.pcd" "${rmuc_dir}/rmuc_2026.obj"
  VERBATIM)
add_custom_target(check-rmuc-map ALL DEPENDS "${CMAKE_CURRENT_BINARY_DIR}/rmuc-map.checked")
install(PROGRAMS scripts/convert-rmuc DESTINATION bin RENAME sentry-convert-rmuc)
install(DIRECTORY assets/cad assets/lidar assets/worlds DESTINATION share/sentry/assets
  PATTERN "__pycache__" EXCLUDE)
install(FILES assets/scene-template.xml DESTINATION share/sentry/assets)
install(FILES config/virtual_mc02.yaml DESTINATION share/sentry/config)
# Defaults are seeded once; a rebuild must not overwrite deployment settings.
set(runtime_configs launch.yaml simulation.yaml)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/config/experiment.yaml")
  list(APPEND runtime_configs experiment.yaml)
endif()
foreach(config IN LISTS runtime_configs)
  install(CODE "
    if(NOT EXISTS \"\$ENV{DESTDIR}\${CMAKE_INSTALL_PREFIX}/share/sentry/config/${config}\")
      file(INSTALL DESTINATION \"\${CMAKE_INSTALL_PREFIX}/share/sentry/config\"
        TYPE FILE FILES \"${CMAKE_CURRENT_SOURCE_DIR}/config/${config}\")
    endif()")
endforeach()
install(CODE "set(SIM_EXECUTABLE \"$<TARGET_FILE:sentry-sim>\")\nset(FFMPEG_EXECUTABLE \"${FFMPEG_EXECUTABLE}\")")
install(SCRIPT cmake/InstallRuntime.cmake)
install(DIRECTORY licenses DESTINATION share/sentry)
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/scripts/package-readme.md")
  install(FILES scripts/package-readme.md DESTINATION . RENAME README.md)
endif()

# Offline comparison only. Neither the simulator nor deployment needs bridge sources.
if(SENTRY_NAVIGATION_TEST_INCLUDE)
  enable_testing()
  add_subdirectory(tests/navigation EXCLUDE_FROM_ALL)
endif()
