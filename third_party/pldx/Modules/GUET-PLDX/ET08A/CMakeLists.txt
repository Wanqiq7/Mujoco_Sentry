cmake_minimum_required(VERSION 3.22)

if(TARGET xr)
  target_include_directories(xr PUBLIC "${CMAKE_CURRENT_LIST_DIR}")
  return()
endif()

project(et08a_host LANGUAGES CXX)

set(LIBXR_SOURCE_DIR "" CACHE PATH "Path to a LibXR checkout")
if(NOT EXISTS "${LIBXR_SOURCE_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "Set LIBXR_SOURCE_DIR to a LibXR checkout")
endif()

set(LIBXR_SYSTEM linux)
set(LIBXR_DRIVER "")
add_subdirectory("${LIBXR_SOURCE_DIR}" libxr)
target_sources(xr PRIVATE "${LIBXR_SOURCE_DIR}/driver/linux/linux_timebase.cpp")
target_include_directories(xr PRIVATE "${LIBXR_SOURCE_DIR}/driver/linux")

add_executable(et08a_sbus_test tests/et08a_sbus_test.cpp)
target_include_directories(et08a_sbus_test PRIVATE "${CMAKE_CURRENT_LIST_DIR}"
    "${CMAKE_CURRENT_LIST_DIR}/../CMD")
target_link_libraries(et08a_sbus_test PRIVATE xr)
enable_testing()
add_test(NAME et08a_sbus_decoder COMMAND et08a_sbus_test)
