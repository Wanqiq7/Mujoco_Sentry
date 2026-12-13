# Third-party source provenance

- MuJoCo C SDK 4.1.0 is resolved from `MUJOCO_ROOT`; installed binaries bundle
  its runtime shared library, independently of Python.
- GLFW 3.4 is included as source from https://github.com/glfw/glfw at tag 3.4.
- `./build.bash` builds incrementally; `./build.bash --clean` resets the CMake
  cache and rebuilds all targets. Set `PLDX_SOURCE_DIR` to a prepared firmware
  checkout. CMake prints the selected paths and builds directly from that tree:
  LibXR (including Eigen headers) from `Middlewares/Third_Party/LibXR`, shared
  modules including Chassis and Gimbal from `Modules/GUET-PLDX/`; PRBS is
  compiled from that Gimbal module. Missing modules fail the build; no vendor
  source fallback is used.
  No Git or XRobot operation is required. Installed runs need no checkout.

Other dependencies are the host TinyXML2, yaml-cpp, libpng, EGL/OpenGL and X11
libraries. CMake's install step copies their resolved runtime dependency tree
and ffmpeg. Host libc and graphics drivers remain platform-provided.

- MuJoCo-LiDAR MID360 pattern and native CPU adaptation: upstream revision
  `e6b879df4b96daaed30ef10fe02650d29048fa9b`, MIT. See `assets/lidar/SOURCE`
  and `assets/lidar/LICENSE`; these ship with the native runtime.
