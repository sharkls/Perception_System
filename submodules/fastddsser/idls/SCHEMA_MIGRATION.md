# Sync Schema Migration

## Goal

将传感器数据链路从历史兼容结构 `CTimeMatchSrcData` 逐步迁移到新的同步结构 `CSyncSensorFrameData`，同时保留分传感器 schema 作为规范化设计参考。

## Current State

- 历史兼容链路：
  - `CVideoSrcData`
  - `CLidarData`
  - `CTimeMatchSrcData`
- 新同步链路：
  - `CSyncSensorFrameData.idl`
  - 生成代码目录：`submodules/fastddsser/data_sync`
  - 生成库：`fastddsser_sync`

## Design Rules

### 1. Topic compatibility

- 旧 topic 可继续保留给尚未迁移的节点
- 新 topic 统一发布 `CSyncSensorFrameData`
- 节点迁移优先采用“双写/双读”，避免一次性切换全链路

### 2. Message ownership

- `CTimeMatchSrcData`：
  - 兼容层
  - 仅用于旧节点稳定运行
- `CSyncSensorFrameData`：
  - 新主 schema
  - 用于 `camera/lidar/radar/imu` 的统一同步表达

### 3. Field semantics

- 所有新子结构统一使用 `base_info: CDataBase`
- 批次结构显式使用 `*_batch`
- 多路传感器统一使用 `vec*Frames`
- 图像/点云外部缓冲统一通过 `*BufferDescriptor`

## Generator Constraint

当前 `fastddsgen` 对多文件共享公共 IDL 的 include 图支持较弱，容易出现：

- `Illegal identifier ... already defined`
- `NullPointerException`

因此当前落地策略是：

- 分传感器 IDL：
  - 作为规范化设计保留
  - 暂不直接纳入默认 `generate.sh`
- `CSyncSensorFrameData.idl`：
  - 采用单文件展开定义
  - 使用 `generate_sync_schema.sh` 单独生成

## Generation Workflow

### Legacy schema

```bash
cd new_system/submodules/fastddsser/idls
./generate.sh
```

### Sync schema

```bash
cd new_system/submodules/fastddsser/idls
./generate_sync_schema.sh
cmake -S /media/sharkls/nv1/Code/lrz/ddsproject/new_system -B /media/sharkls/nv1/Code/lrz/ddsproject/new_system/build
cmake --build /media/sharkls/nv1/Code/lrz/ddsproject/new_system/build --target fastddsser_sync -- -j4
```

## Recommended Migration Order

1. `sensor_hub`
   - 在旧 topic 旁路新增同步 schema topic
   - 将相机/雷达数据同时映射为 `CSyncSensorFrameData`
2. `time_sync`
   - 先改为读取 `CSyncSensorFrameData`
   - 验证多相机批次和时间戳语义
3. `vision_perception`
   - 从 `camera_batch` 读取多相机数据
4. `lidar_perception`
   - 从 `lidar_batch` 读取点云数据
5. `radar_perception`
   - 从 `radar_batch` 读取毫米波数据
6. 全链路验证通过后，逐步下线 `CTimeMatchSrcData`

## Near-term Rule

在 `vision_perception / lidar_perception / radar_perception` 完成迁移之前：

- 不要移除旧 topic
- 不要删除 `CTimeMatchSrcData`
- 新代码优先围绕 `CSyncSensorFrameData` 开发
