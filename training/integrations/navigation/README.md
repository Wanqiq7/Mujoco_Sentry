# 可选导航适配

核心训练、CPU 评估、导出和正式固件 C++ 验收均不导入本目录，不查找导航程序。

仅当需要额外整车联调时，显式执行：

```sh
sentry-pitch validate-simulator --sim-executable /absolute/path/to/program \
  --run /absolute/path/to/training/output/pitch/RUN_ID -- --explicit-program-arguments
```

程序参数由调用者明确提供。工作目录是该训练运行下新建的 `navigation_integration/` 子目录。该命令不启动 ROS、不猜测配置、不构建根工程；外部程序必须在 60 秒内结束。联调结果不能替代正式固件数值、边界与闭环验收。
