add_executable(sentry-navigation-check probe.cpp ../../native/app/app.cpp)
target_include_directories(sentry-navigation-check PRIVATE ../../native/app
  "${SENTRY_NAVIGATION_TEST_INCLUDE}")
foreach(module IN ITEMS HostData SharedTopic SharedTopicClient)
  target_include_directories(sentry-navigation-check PRIVATE "${firmware_root}/Modules/GUET-PLDX/${module}")
endforeach()
target_link_libraries(sentry-navigation-check PRIVATE sentry_session sentry_gamepad SDL2::SDL2)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_test(NAME navigation-detectors
  COMMAND "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}")
add_test(NAME posture-pitch-reference
  COMMAND sentry-posture-pitch-check
    --assets "${PROJECT_SOURCE_DIR}/assets"
    --config "${PROJECT_SOURCE_DIR}/config/simulation.yaml"
    --scene flat --xml "${CMAKE_CURRENT_BINARY_DIR}/posture-pitch.xml"
    --rebuild-xml --no-lidar --headless)
