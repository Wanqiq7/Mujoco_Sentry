cmake_minimum_required(VERSION 3.22)
project(free_fall LANGUAGES CXX)

set(MUJOCO_ROOT "$ENV{HOME}/.local/opt/mujoco-4.1.0" CACHE PATH "MuJoCo C SDK")
find_path(MUJOCO_INCLUDE mujoco/mujoco.h HINTS "${MUJOCO_ROOT}/include" REQUIRED)
find_library(MUJOCO_LIBRARY mujoco HINTS "${MUJOCO_ROOT}/lib" REQUIRED)
find_package(Python3 3.9 REQUIRED COMPONENTS Interpreter)

add_executable(falling_ball falling_ball.cpp)
target_compile_features(falling_ball PRIVATE cxx_std_17)
target_include_directories(falling_ball PRIVATE "${MUJOCO_INCLUDE}")
target_link_libraries(falling_ball PRIVATE "${MUJOCO_LIBRARY}")
target_compile_options(falling_ball PRIVATE -Wall -Wextra -Wpedantic)

enable_testing()
foreach(case IN ITEMS pause_and_step repeat_drop reset_mid_drop invalid_request)
  add_test(NAME ${case} COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/check_drop.py"
           "$<TARGET_FILE:falling_ball>" "DropTest.test_${case}")
  set_tests_properties(${case} PROPERTIES TIMEOUT 15)
endforeach()
