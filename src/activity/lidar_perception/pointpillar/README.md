# pointpillar

本目录承载 `lidar_perception` 当前接入的 PointPillars 本地副本。

## 目录结构

```text
pointpillar/
├── common/          # TensorRT / CUDA 公共工具
├── model/           # 本地模型文件
└── pointpillar/     # voxelization / backbone / postprocess / plugin
```

## 源码来源

当前代码来源于外部工程：

- `/media/sharkls/nv1/Code/Lidar_AI_Solution/CUDA-PointPillars`

已复制到当前仓库内，目的是：

- 避免 `lidar_perception` 继续依赖仓库外路径
- 方便后续与 `centerpoint/` 并列维护
- 允许在当前工程内做针对车端环境的定制补丁

## 当前模型

当前默认模型文件位于：

- `model/pointpillar.plan`
- `model/pointpillar.onnx`

`lidar_perception.cfg` 默认会读取：

- `new_system/src/activity/lidar_perception/pointpillar/model/pointpillar.plan`

运行时会通过 `ProjectConfigPath(...)` 转为工程内绝对路径。

## 编译入口

当前 PointPillars 不是单独编成独立库，而是直接由：

- [new_system/src/activity/lidar_perception/CMakeLists.txt](/media/sharkls/nv1/Code/lrz/ddsproject/new_system/src/activity/lidar_perception/CMakeLists.txt:1)

把以下源码并入 `lidar_perception_activity`：

- `pointpillar/pointpillar/*.cpp`
- `pointpillar/pointpillar/*.cu`
- `pointpillar/common/tensor.cu`
- `pointpillar/common/tensorrt.cpp`

实际推理入口在：

- [pointpillars_adapter.cpp](/media/sharkls/nv1/Code/lrz/ddsproject/new_system/src/activity/lidar_perception/pointpillar/pointpillars_adapter.cpp:1)

## 已做补丁

当前已经做过的本地补丁：

1. 将源码与模型复制进 `new_system/src/activity/lidar_perception/pointpillar/`
2. 将 `lidar_perception` 的 include / source / model path 全部切到仓库内路径
3. 修复 `lidar-postprocess.cu` 中 `bndbox_num_ == 0` 时仍调用 NMS 导致
   `cudaErrorInvalidConfiguration` 的问题

当前补丁位置：

- [lidar-postprocess.cu](/media/sharkls/nv1/Code/lrz/ddsproject/new_system/src/activity/lidar_perception/pointpillar/pointpillar/lidar-postprocess.cu:465)

## 当前局限

- 结果已经能跑通，但部分输入点云存在 `NaN`
- 某些检测框尺寸异常，说明仍需做点云清洗和坐标系/量纲对齐
- 当前输出仍复用 `CAlgResult`，后续可再整理为更清晰的 lidar 专用结果结构

## 后续规划

`lidar_perception` 目录后续建议并列维护：

```text
lidar_perception/
├── pointpillar/
├── centerpoint/
└── ...
```

PointPillars 保持为一套独立算法实现，不把算法细节再塞回 activity 主文件。
