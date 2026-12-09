# EventBinder

按产品配置把源模块的事件映射到目标模块的事件。模块只依赖 LibXR 的事件接口，参与绑定的对象通过 `GetEvent()` 提供入口，也可以直接传入 `LibXR::Event*`。

使用 xrobot 1.0.1 的 `module` / 有序 `args`，实例按依赖顺序创建：

```yaml
- id: event_binder
  module: GUET-PLDX/EventBinder
  args:
  - modules:
    - EventBinder::ModuleInfo{"et08a", et08a}
    - EventBinder::ModuleInfo{"gimbal", gimbal}
  - event_binding_groups:
    - EventBinder::BindingGroup{{EventBinder::EventBinding{"et08a", ET08A::SwitchEvent::SC_UP, "gimbal", GimbalEvent::SET_MODE_COMMON}}}
```

`modules` 的名称须与绑定条目一致。构造函数完成全部事件绑定；源模块自行处理首次输入与重连同步。ET08A 在首次 `OnMonitor()` 后开放控制，并在下一帧有效输入时同步当前 SC 档位。产品完整绑定见 BSP 的 `User/RobotConfig/sentry_gimbal.yaml`。

`OnMonitor()` 无额外动作，无必需硬件或其他模块依赖。
