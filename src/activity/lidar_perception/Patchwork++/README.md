# Patchwork++

本目录承载 `lidar_perception` 的模型前点云预处理过滤器。

当前已接入：

- `patchworkpp_ground_filter`
  基于 Patchwork++ 的 C++ 地面分割逻辑，
  用于在检测模型前剔除地面点。
- `patchworkpp/`
  当前 `lidar_perception` 实际使用到的 Patchwork++ 相关头文件与源码本地副本：
  - `include/patchwork/types.h`
  - `include/patchwork/plane_fit.h`
  - `include/patchwork/patchworkpp.h`
  - `src/plane_fit.cpp`
  - `src/patchworkpp.cpp`

## 当前行为

- 开关由 `conf/activity/lidar_perception.cfg` 的 `ground_filter.enable_ground_removal` 控制
- 当前实现使用 Patchwork++ 原始 C++ CPU 算法完成地面/非地面划分
- 输出保留原始点维度，只按非地面索引重排点云
- 过滤完成后，非地面点再进入 PointPillars / CenterPoint 的后续预处理和推理链路

## 说明

Patchwork++ 当前并未直接迁移到 GPU。

原因是它本体包含：

- CZM 分区
- patch 级排序
- plane fitting / PCA
- 时序回退与自适应阈值更新

这不是现有少量 CUDA kernel 可以直接平移的类型；若要完整 GPU 化，基本等价于重写一版算法。
