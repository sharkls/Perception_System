# centerpoint

本目录是 `lidar_perception` 后续接入 CenterPoint 的预留骨架。

## 目标

- 与 `pointpillar/` 并列维护
- 后续在当前工程内完成模型、预处理、后处理和推理适配
- 不把 CenterPoint 具体实现堆进 `lidar_perception_activity.cpp`

## 预期结构

```text
centerpoint/
├── common/
├── model/
├── centerpoint/
└── README.md
```

## 当前状态

- 仅保留骨架目录
- 尚未接入任何源码和模型
- `CMakeLists.txt` 只作为占位说明，不参与当前编译
