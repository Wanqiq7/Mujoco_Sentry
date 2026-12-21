# 自由落体时序测试

在 Linux 上用独立的 MuJoCo C SDK、CMake 3.22+、C++17 和 Python 3.9+ 运行。
从仓库根目录执行以下命令。SDK 安装在其他位置时，给第一条命令追加 `-DMUJOCO_ROOT=/path/to/sdk`。

```sh
cmake -S tests/free_fall -B build-free-fall -DCMAKE_BUILD_TYPE=Release
cmake --build build-free-fall
ctest --test-dir build-free-fall --output-on-failure
```

Python 测试进程通过本地 Unix 域套接字请求单步或读取状态。子进程只模拟一颗从
2 m 高处自由下落的小球，固定步长为 1 ms。场景内没有地面和执行器。

- 暂停 50 ms 后，逻辑时间、高度和速度保持不变。
- 分别用连续和间歇请求推进 500 步，逐步核对半隐式欧拉积分结果，并比较两次轨迹。
- 在第 100 步结束旧进程，启动新进程，核对初态和首步。
- 未知指令和一次发送多条指令均应被拒绝。

测试只覆盖这个固定场景。它不加载主工程、固件或 ROS，也不验证应用线程调度、硬件时序或实际运行倍率。
