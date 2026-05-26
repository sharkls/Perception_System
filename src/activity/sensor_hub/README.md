# sensor_hub_activity

该目录承载数据采集节点实现。

## 当前结构

```text
sensor_hub/
├── sensor_hub_activity.cpp        # activity 编排层：配置、生命周期、DDS 发布、聚合
├── camera/
│   └── camera_source.cpp          # 相机采集 source：jetson_dmabuf
├── lidar/
│   └── rs_lidar_source.cpp        # 速腾雷达采集 source：rs_driver -> CSyncLidarFrameData
├── radar/
│   └── radar_source.cpp           # 毫米波采集 source 骨架，后续接真实设备
├── imu/
│   └── imu_source.cpp             # IMU 采集 source 骨架，后续接真实设备
└── rs_driver/                     # RoboSense 官方驱动子目录
```

对应头文件位于：

- `include/activity/sensor_hub/sensor_hub_activity.hpp`
- `include/activity/sensor_hub/sensor_types.hpp`
- `include/activity/sensor_hub/camera/camera_source.hpp`
- `include/activity/sensor_hub/lidar/rs_lidar_source.hpp`
- `include/activity/sensor_hub/radar/radar_source.hpp`
- `include/activity/sensor_hub/imu/imu_source.hpp`

## 当前职责

- 负责多相机、激光雷达、毫米波、组合导航等采集入口的统一承载
- 负责采集后端选择和参数装配
- 负责由 `sensor_hub_activity` 编排各 source 的启动、停止和发布
- 负责由父线程统一聚合各相机最新帧，并通过同一个 sync topic 发布
- 负责在 Jetson 平台下使用共享缓冲机制发布图像元数据和 token

## 当前采集后端

- `jetson_dmabuf`
  当前主路径，使用 `NvBufSurf::NvAllocate + V4L2_MEMORY_DMABUF`，尽量减少 CPU 拷贝
- `rs_driver`
  当前用于速腾激光雷达在线采集，直接输出 `CSyncSensorFrameData.lidar_batch`

## 当前内部表示

- 相机 source：
  直接产出 `CSyncCameraFrameData`
- 激光雷达 source：
  对外直接产出 `CSyncLidarFrameData`
- `sensor_hub_activity`：
  只负责编排各 source，并拼装 `CSyncSensorFrameData`
- `PointCloudT<PointXYZIRT>`：
  仅保留在 `rs_lidar_source` 内部，作为 `rs_driver` 适配层细节

## 当前图像链路

`camera -> NvBufSurface/dmabuf -> token -> /sensor_hub/camera/sync_frame`

说明：

- 主路径不再按相机拆分 topic
- 同类型设备共用一个 sync publish topic，例如相机共用 `/sensor_hub/camera/sync_frame`
- batch 负载使用 `CSyncSensorFrameData.camera_batch`
- 只发布共享缓冲 token、平面信息、像素格式、尺寸等元数据
- 下游节点通过 token 从本机共享缓冲注册表获取 `dmabuf fd`
- `sensor_hub_activity` 作为父线程统一聚合并发布同步帧

## 配置

`sensor_hub.cfg` 里当前关键配置分组：

- `dds`
- `topic`
- `cameras`

补充说明：

- `topic.camera_sync_publish_topic` 是新同步 schema 的相机 topic
- `topic.lidar_sync_publish_topic` 是新同步 schema 的激光雷达 topic
- `topic.radar_publish_topic` 为后续同类型 batch topic 预留
- `cameras { ... }` 重复块用于配置同类型多相机，每个相机对应一个采集线程
- `lidar { ... }` 用于配置速腾雷达在线采集，当前支持 `RSAIRY`
- `radar/` 与 `imu/` 当前已经预留了 source 骨架，待真实设备接入后补驱动实现
- 当前示例文件默认给出了两路相机模板，后续新增相机时直接复制 `cameras { ... }` 块并修改 `device / camera_id / token_prefix` 即可
- 当前会先由各采集 source 更新本地最新帧，再由父线程聚合成一个 batch 消息发布
- 每路相机可以配置独立的 `registry_socket_path`，视觉节点会优先使用消息内携带的路径恢复 `dmabuf fd`
- `registry_socket_path` 为空时会按 `camera_id` 自动生成独立路径，避免多相机抢同一个 socket

## 当前雷达链路

`RoboSense Airy 96 -> rs_driver -> PointCloudT<PointXYZIRT> -> CSyncSensorFrameData.lidar_batch -> DDS`

说明：

- 当前雷达消息通过 `/sensor_hub/lidar/sync_frame` 发布到 `CSyncSensorFrameData.lidar_batch`
- 已新增独立 IDL 草案 `submodules/fastddsser/idls/CLidarFrameData.idl`，用于后续进一步拆分雷达专用链路
- 当前发布时会把 `PointXYZIRT` 重打包为 float 序列 `[x, y, z, intensity, ring]`，并优先写入本机共享缓冲；sync 消息主路径只携带点云元数据、token 和 registry socket
- `sensor_address` 当前只保留在配置中作为设备元信息，`rs_driver` 在线模式主要依赖本机 `host_address + msop/difop port` 收包

## 新同步 schema 接入状态

- `sensor_hub` 当前只发布 sync schema：
  - 相机发布 `/sensor_hub/camera/sync_frame`
  - 激光雷达发布 `/sensor_hub/lidar/sync_frame`
- `time_sync` 当前已切到读取：
  - `/sensor_hub/camera/sync_frame`
  - 消息类型 `CSyncSensorFrameData`
- `vision_perception / lidar_perception / radar_perception` 已迁移到 `CSyncSensorFrameData`

## 雷达单独联调

- 默认入口仍读取 `conf/activity/sensor_hub.cfg`
- 如果当前只想拉起雷达，不想受相机设备影响，可使用 `conf/activity/sensor_hub_lidar_only.cfg`
- 运行前设置环境变量：
  `NEW_SYSTEM_SENSOR_HUB_CONFIG=/abs/path/to/new_system/conf/activity/sensor_hub_lidar_only.cfg`

## 维护原则

- 采集节点只做采集和发布，不做算法推理
- `sensor_hub_activity` 只负责编排，不承载各传感器的驱动细节
- 新增传感器时优先新增独立 source，而不是继续堆进 activity 主文件
- 各类 source 统一以 sync schema 结构对外暴露，避免在 activity 层再做旧结构转换
- Jetson 平台统一走 `jetson_dmabuf`
