# Third-party source provenance

- MuJoCo C SDK 4.1.0 is resolved from `MUJOCO_ROOT`; installed binaries bundle
  its runtime shared library, independently of Python.
- GLFW 3.4 is included as source from https://github.com/glfw/glfw at tag 3.4.
- `./build.bash` compiles the complete application from the unique `firmware/`
  checkout, using the official XRobot generator and the firmware-owned generation
  entry. Both embedded and simulated builds consume that application definition.
  LibXR/Eigen come from `firmware/Middlewares/Third_Party/LibXR`; modules from
  `firmware/Modules`, PRBS from `firmware/Middlewares/Third_Party/prbs_isid`.
  Installed runs need neither checkout nor generator.

Other dependencies are the host TinyXML2, yaml-cpp, libpng, EGL/OpenGL and X11
libraries. CMake's install step copies their resolved runtime dependency tree
and ffmpeg. Host libc and graphics drivers remain platform-provided.

- MuJoCo-LiDAR MID360 pattern and native CPU adaptation: upstream revision
  `e6b879df4b96daaed30ef10fe02650d29048fa9b`, MIT. See `assets/lidar/SOURCE`
  and `assets/lidar/LICENSE`; these ship with the native runtime.
