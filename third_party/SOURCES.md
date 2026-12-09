# Third-party source provenance

- MuJoCo C SDK 4.1.0 is resolved from `MUJOCO_ROOT`; installed binaries bundle
  its runtime shared library, independently of Python.
- GLFW 3.4 is included as source from https://github.com/glfw/glfw at tag 3.4.
- LibXR source is copied from the firmware checkout at commit
  `5161373dbe6d9d9fb1904d90e0ebd4344a44047a` (including its local source state).
- GUET-PLDX controllers are snapshots of the firmware's tracked authority
  `tools/vendor/Gimbal`, `tools/vendor/Chassis`, and `tools/vendor/PowerControl`.
  Their current byte hashes are generated as `build/control-sources.sha256`.
  Changes belong in that authority, then are explicitly copied here and tested.
- `-DPLDX_SOURCE_DIR=/path/to/PLDX_Template_mc02` selects development mode;
  CMake prefers tracked vendor authority over generated module checkouts, records
  the actual hashes, and directly compiles those headers. No XRobot generator is
  invoked by this simulator's build.

Other dependencies are the host TinyXML2, yaml-cpp, libpng, EGL/OpenGL and X11
libraries. CMake's install step copies their resolved runtime dependency tree
and ffmpeg. Host libc and graphics drivers remain platform-provided.

- MuJoCo-LiDAR MID360 pattern and native CPU adaptation: upstream revision
  `e6b879df4b96daaed30ef10fe02650d29048fa9b`, MIT. See `assets/lidar/SOURCE`
  and `assets/lidar/LICENSE`; these ship with the native runtime.
