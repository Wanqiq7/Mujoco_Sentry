# ImuLink — ATOM V5.3 Classic CAN

本 BSP 在 GUET-PLDX/ImuLink `09cce277e5357299c2f487dff592c3355282f18c` 的数据类型、安装旋转和解析器基础上接入 ATOM V5.3 的 Classic CAN。参考协议为 xrobot-org/atom-sdk `08c1787f53923f0df1dda4526d51721d8b1fe76c`。此版本的 `ImuLink` 构造函数接收 `LibXR::CAN&`；旧 UART 解析器保留为独立协议工具和回归用例。

标准帧 DLC8，基础 ID 加 0 为 acceleration、加 1 为 gyro、加 3 为 Euler、加 4 为 quaternion。三轴字段为 little-endian 21-bit unsigned，分别映射 ±24g、±2000°/s、±pi rad（Euler 为 pitch,roll,yaw）；四元数为 little-endian int16 w,x,y,z，除以32767并归一化。基础 ID 加 2 没有文档化的时间戳定义。

产品只开启 gyro 与 quaternion 各 500 Hz。接收回调仅入队并捕获本地接收时间，`OnMonitor()` 每 1 ms 最多处理 32 帧，溢出计数见 `GetDroppedFrames()`。每种测量只在该帧到来时发布，gyro 与姿态任一超过100ms，`IsOnline()` 返回false；重复调用不会把缓存变成新测量。getter与OnMonitor在同一所属任务调用，实例随静态产品存活。

向量按 `rotation * vector` 变换，姿态按 `sensor_quaternion * rotation.conjugate()` 变换，Euler从变换后的四元数导出。CAN未携带设备采样/同步时钟，使用本地CAN接收时刻作为Topic时间戳，不产生虚构的time_sync。

可编辑源位于本仓库 `tools/vendor/ImuLink`。运行 `python3 tools/package_dm_imu.py --module ImuLink` 产生确定性bundle，更新模块请求和锁后由 `xrobot setup --frozen` 恢复。设备配置和完整接线见主工程 `docs/single-board-bringup.md`。

```sh
cmake -S Modules/GUET-PLDX/ImuLink -B build/tests/ImuLink -G Ninja -DLIBXR_SOURCE_DIR="$PWD/Middlewares/Third_Party/LibXR"
cmake --build build/tests/ImuLink
ctest --test-dir build/tests/ImuLink --output-on-failure
```

UART 解析工具与 CAN 接收路径共用 `TransformAttitude()`，由 LibXR 完成安装四元数运算和 Euler 转换。CAN 仍逐项发布，并保留各帧的原始接收时间。
