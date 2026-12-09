# CMakeLists.txt for Gimbal

# Add module to include path
target_include_directories(xr PUBLIC ${CMAKE_CURRENT_LIST_DIR})

# Auto-include source files
file(GLOB MODULE_GIMBAL_SRC
    "${CMAKE_CURRENT_LIST_DIR}/*.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/*.c"
)

target_sources(xr PRIVATE ${MODULE_GIMBAL_SRC})

# The identification pipeline is shared by the firmware and host regressions.
target_sources(xr PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}/third_party/prbs_isid/src/prbs_excitation.c"
    "${CMAKE_CURRENT_LIST_DIR}/third_party/prbs_isid/src/nonparametric_id.c"
    "${CMAKE_CURRENT_LIST_DIR}/third_party/prbs_isid/src/parametric_isid.c"
    "${CMAKE_CURRENT_LIST_DIR}/third_party/prbs_isid/src/prbs_isid.c"
)
target_include_directories(xr PUBLIC
    "${CMAKE_CURRENT_LIST_DIR}/third_party/prbs_isid/include"
)
