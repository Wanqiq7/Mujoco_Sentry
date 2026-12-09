# 坡度重力补偿与场景显示

坡台和解析接触共享 `config/simulation.yaml` 的起点、宽度、缓坡、主坡和平台参数。原生模型生成器使用随附 CAD 资源；不依赖原 CAD 工作目录。地形保留分段平面和有限宽度，侧壁不模拟碰撞。

真实 Omni 从反馈四元数和 CAD 质量计算坡面重力补偿。B 切换补偿，CSV 和面板分别保留重力投影、补偿需求、四轮分配及最终输出。三维场景显示重力、补偿合力、各轮补偿方向，窗口和 EGL 离屏输出复用同一场景入口。

```sh
./build/sentry-sim --headless --duration 10 --slope-angle 13 --chassis-spin -6 --check --csv output/fixed.csv
./build/sentry-sim --headless --duration 10 --slope-angle 13 --variable-rotor --rotor-seed 1 --check --csv output/variable.csv
./build/sentry-sim --headless --duration 10 --slope-angle 13 --chassis-spin -6 --contact-step .00005 --check
```

`--slope-angle` 从主坡中点开始，`--check` 检查净位移小于 4 cm、拟合漂移速度小于 4 mm/s。关闭 B 是对照实验，不意味着位置保持。自然驶入坡台使用 WASD 或移动剖面；测试包含出生点的前向移动和逐轮跨坡接触。

接触参考系通过 `analytic_contact_reference` 验证，双倍子步通过 `contact_half_step` 验证；结果见 `validation/acceptance.md`。
