# New System Workspace

该目录用于承载新一代系统代码，不覆盖当前仓库的既有实现。

目标：

- 保留 FastDDS 作为中间件
- 保留 Activity 作为最小运行单元
- 按“采集、同步、感知、融合、规划、系统管理”重新组织代码
- 支持渐进迁移，而不是一次性替换旧系统

当前已落地的工程骨架：

```text
new_system/
├── CMakeLists.txt
├── cmake/
├── include/
├── src/
├── conf/
└── submodules/
```

当前通信层已按 `FastDDS-Demo` 的模式补齐骨架：

- `DdsNode`
- `DdsReader<T>`
- `DdsWriter`
- `DdsConfig`
- `DdsMessageInfo`

对应代码位置：

- `include/core/fastdds/`
- `src/core/fastdds/`

当前已经落地的关键节点实现：

- `sensor_hub_activity`
  Jetson 采集主路径，使用 `jetson_dmabuf` 发布元数据和共享缓冲 token
- `vision_perception_activity`
  视觉感知主路径，已按 `yolov11 / preprocess / core / postprocess` 三层结构拆分

后续建议在该目录下继续扩展：

- `include/activity/...`
- `src/activity/...`
- `conf/activity/...`
- `conf/system/...`
- `cmake/platform.cmake`
- `cmake/thirdparty.cmake`
- `cmake/activity_macros.cmake`

详细重构方案见 [Architecture.md](Architecture.md) 中的“新系统重构规划”章节。
