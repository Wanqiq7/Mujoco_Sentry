file(GET_RUNTIME_DEPENDENCIES
 EXECUTABLES "${SIM_EXECUTABLE}" "${FFMPEG_EXECUTABLE}"
 RESOLVED_DEPENDENCIES_VAR libraries UNRESOLVED_DEPENDENCIES_VAR unresolved
 PRE_EXCLUDE_REGEXES "^linux-vdso" "^ld-linux"
 POST_EXCLUDE_REGEXES "/libc\\.so" "/libm\\.so" "/libpthread\\.so" "/libdl\\.so" "/librt\\.so" "/ld-linux")
if(unresolved)
 message(FATAL_ERROR "Unresolved runtime dependencies: ${unresolved}")
endif()
foreach(library IN LISTS libraries)
 file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/lib" TYPE SHARED_LIBRARY FOLLOW_SYMLINK_CHAIN FILES "${library}")
endforeach()
file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/tools" TYPE PROGRAM FILES "${FFMPEG_EXECUTABLE}")
