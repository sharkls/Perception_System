## 新系统重构规划

### 目标
在保留 FastDDS 作为中间件、保留 Activity 作为基本运行单元的前提下，重构当前系统为清晰的分层架构：

- 一个进程对应一个 Activity
- 一个 Activity 对应一个主配置文件
- 算法实现继续放在 Activity 路径下参与编译
- 采集、同步、感知、融合、规划、系统管理彻底解耦

新系统代码路径预留为：

```
new_system/
```

该路径用于承载新一代系统代码，不直接覆盖当前 `src/`、`include/`、`conf/` 结构，便于渐进迁移和双轨维护。

### 顶层目录约束

新系统建议保留独立的 `submodules/` 目录，用于统一管理消息序列化、DDS 序列化和第三方依赖。这里不是可选项，而是目录规范的一部分。

推荐顶层结构：

```text
new_system/
├── CMakeLists.txt
├── README.md
├── Architecture.md
├── include/
├── src/
├── conf/
└── submodules/
```

`submodules/` 下固定包含三个一级目录：

- `fastddsser/`
- `protoser/`
- `thirdparty/`

职责定义如下：

#### fastddsser

用于存放基于 FastDDS IDL 生成或封装的消息类型、`PubSubTypes`、DDS 适配代码。

建议内容：

- IDL 定义
- 生成后的 DDS 类型
- 与 DDS 传输直接相关的辅助封装

要求：

- 只承载 DDS 相关序列化内容
- 不混入业务算法代码
- 不混入 protobuf 生成结果

#### protoser

用于存放 protobuf 消息定义、配置 proto、生成后的 `pb.h/pb.cc`，以及配置文件解析适配代码。

建议内容：

- Activity 配置 proto
- 系统级配置 proto
- 算法参数 proto
- 业务消息中需要 protobuf 持久化的部分

要求：

- 只承载 protobuf 相关内容
- 与 `fastddsser` 分离
- 配置消息和持久化消息统一归口

#### thirdparty

用于存放所有三方库。该目录必须执行统一布局，否则后续 CMake、交叉编译和平台切换都会失控。

强制目录规则：

- 每个三方库目录下必须有 `include/`
- 每个三方库目录下必须有 `lib/`
- `lib/` 下必须按平台分目录
- 当前至少支持：
  - `lib/x86/`
  - `lib/aarch64/`

标准示例：

```text
new_system/submodules/thirdparty/
├── fastdds/
│   ├── include/
│   └── lib/
│       ├── x86/
│       └── aarch64/
├── protobuf/
│   ├── include/
│   └── lib/
│       ├── x86/
│       └── aarch64/
├── opencv/
│   ├── include/
│   └── lib/
│       ├── x86/
│       └── aarch64/
└── yaml-cpp/
    ├── include/
    └── lib/
        ├── x86/
        └── aarch64/
```

不允许的情况：

- 某些库只有 `lib/` 没有 `include/`
- 某些库只有 `include/` 没有 `lib/`
- 库文件直接平铺在 `thirdparty/` 根目录
- `lib/` 下不分平台
- 同一个库把 `x86`、`aarch64` 混在同一级目录

这样约束的原因很直接：

- CMake 可以统一做 `include_directories` 和 `link_directories`
- 平台切换时不需要改业务代码目录
- 交叉编译时路径规则稳定
- 新增三方库时不会破坏已有工程组织

### CMake 组织方式

新系统建议采用“顶层统一平台判定 + 公共依赖注册 + Activity 按需链接”的方式组织 CMake。

目标：

- 顶层只负责平台、输出路径、公共依赖和子目录调度
- `submodules/` 下的依赖只注册一次
- 每个 Activity 只声明自己真正需要的依赖
- `x86` 和 `aarch64` 的库路径自动切换

推荐结构：

```text
new_system/
├── CMakeLists.txt
├── cmake/
│   ├── platform.cmake
│   ├── thirdparty.cmake
│   └── activity_macros.cmake
├── include/
├── src/
└── submodules/
```

建议职责分工如下：

#### 顶层 `CMakeLists.txt`

职责：

- 设置 C++ 标准
- 判定平台
- 设置输出目录
- 引入 `cmake/platform.cmake`
- 引入 `cmake/thirdparty.cmake`
- 添加各 Activity 子目录

#### `cmake/platform.cmake`

职责：

- 统一识别平台架构
- 导出标准变量

建议导出变量：

- `NS_PLATFORM`
- `NS_PLATFORM_LIB_DIR`
- `NS_THIRDPARTY_ROOT`
- `NS_FASTDDSSER_ROOT`
- `NS_PROTOSER_ROOT`

推荐平台值：

- `x86`
- `aarch64`

#### `cmake/thirdparty.cmake`

职责：

- 注册所有第三方头文件路径
- 注册所有第三方库搜索路径
- 封装按平台选择库目录的逻辑
- 为业务模块暴露统一的 imported target 或变量

#### `cmake/activity_macros.cmake`

职责：

- 封装 Activity 的可执行文件或库创建逻辑
- 统一 include 路径、公共依赖、安装路径、输出路径

### 平台自动选择规则

建议不要让每个 Activity 自己拼第三方路径，而是在 `platform.cmake` 中统一计算：

```cmake
if(CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64|amd64)$")
    set(NS_PLATFORM "x86")
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
    set(NS_PLATFORM "aarch64")
else()
    message(FATAL_ERROR "Unsupported architecture: ${CMAKE_SYSTEM_PROCESSOR}")
endif()
```

然后统一生成：

```cmake
set(NS_THIRDPARTY_ROOT ${CMAKE_CURRENT_LIST_DIR}/../submodules/thirdparty)
```

某个三方库的标准路径就固定为：

```cmake
set(FASTDDS_ROOT ${NS_THIRDPARTY_ROOT}/fastdds)
set(FASTDDS_INCLUDE_DIR ${FASTDDS_ROOT}/include)
set(FASTDDS_LIB_DIR ${FASTDDS_ROOT}/lib/${NS_PLATFORM})
```

这样平台切换时只变 `NS_PLATFORM`，业务层不需要改目录。

### 第三方库注册建议

建议为每个三方库建立统一 imported target，而不是在业务目录里直接写裸 `link_directories`。

示例：

```cmake
add_library(thirdparty_fastdds INTERFACE)
target_include_directories(thirdparty_fastdds INTERFACE
    ${NS_THIRDPARTY_ROOT}/fastdds/include
)
target_link_directories(thirdparty_fastdds INTERFACE
    ${NS_THIRDPARTY_ROOT}/fastdds/lib/${NS_PLATFORM}
)
target_link_libraries(thirdparty_fastdds INTERFACE
    fastdds
    fastcdr
)
```

另一个示例：

```cmake
add_library(thirdparty_yamlcpp INTERFACE)
target_include_directories(thirdparty_yamlcpp INTERFACE
    ${NS_THIRDPARTY_ROOT}/yaml-cpp/include
)
target_link_directories(thirdparty_yamlcpp INTERFACE
    ${NS_THIRDPARTY_ROOT}/yaml-cpp/lib/${NS_PLATFORM}
)
target_link_libraries(thirdparty_yamlcpp INTERFACE
    yaml-cpp
)
```

优点：

- Activity 的 `CMakeLists.txt` 会更短
- 依赖关系更清楚
- 平台切换逻辑集中
- 不容易出现漏配 include 或 lib 的情况

### Activity 的 CMake 写法建议

每个 Activity 子目录只关注三件事：

- 源文件列表
- 私有头文件目录
- 它真正依赖哪些公共 target

示例：

```cmake
add_executable(sensor_hub_activity
    sensor_hub_activity.cpp
    camera/camera_reader.cpp
    lidar/lidar_reader.cpp
    radar/radar_reader.cpp
    ins/ins_reader.cpp
)

target_include_directories(sensor_hub_activity PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(sensor_hub_activity PRIVATE
    thirdparty_fastdds
    thirdparty_yamlcpp
)
```

感知节点示例：

```cmake
add_executable(vision_perception_activity
    vision_perception_activity.cpp
    detector/object_detector.cpp
    lane/lane_detector.cpp
    traffic_light/traffic_light_detector.cpp
)

target_link_libraries(vision_perception_activity PRIVATE
    thirdparty_fastdds
    thirdparty_yamlcpp
    thirdparty_opencv
    thirdparty_tensorrt
)
```

要求：

- Activity 不直接感知 `x86` 或 `aarch64`
- Activity 不直接拼 `submodules/thirdparty/.../lib/x86`
- 平台相关逻辑只允许出现在公共 CMake 模块中

### fastddsser 与 protoser 的 CMake 建议

`fastddsser/` 和 `protoser/` 建议各自编译为独立 target，再被 Activity 复用。

示例目标：

- `newsys_fastddsser`
- `newsys_protoser`

示例：

```cmake
add_library(newsys_fastddsser STATIC
    ${FASTDDSSER_SRC_FILES}
)

target_include_directories(newsys_fastddsser PUBLIC
    ${NS_FASTDDSSER_ROOT}/include
)

target_link_libraries(newsys_fastddsser PUBLIC
    thirdparty_fastdds
)
```

```cmake
add_library(newsys_protoser STATIC
    ${PROTOSER_SRC_FILES}
)

target_include_directories(newsys_protoser PUBLIC
    ${NS_PROTOSER_ROOT}/include
)

target_link_libraries(newsys_protoser PUBLIC
    thirdparty_protobuf
)
```

然后 Activity 统一依赖：

```cmake
target_link_libraries(fusion_tracking_activity PRIVATE
    newsys_fastddsser
    newsys_protoser
    thirdparty_fastdds
    thirdparty_yamlcpp
)
```

### 输出目录建议

建议统一输出：

```text
new_system/output/
├── bin/
├── lib/
└── gen/
```

其中：

- `bin/` 放 Activity 可执行文件
- `lib/` 放 `fastddsser`、`protoser` 和公共库
- `gen/` 放自动生成代码

顶层 CMake 可统一设置：

```cmake
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/output/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/output/lib)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${PROJECT_SOURCE_DIR}/output/lib)
```

### 依赖接入要求

为了避免新系统重新变成杂乱状态，新增第三方库时建议强制执行以下流程：

1. 在 `submodules/thirdparty/<libname>/` 下创建标准目录
2. 放入 `include/`
3. 放入 `lib/x86/`
4. 放入 `lib/aarch64/`
5. 在 `cmake/thirdparty.cmake` 中注册该库
6. 在需要的 Activity 中按 target 链接

不允许：

- 在 Activity 目录中直接写死某个三方库绝对路径
- 在不同 Activity 中重复注册同一个第三方库
- 某个三方库只补一个平台版本

### 依赖组织原则

新系统依赖按下面三层组织：

#### 第一层：系统基础依赖

- `thirdparty/fastdds`
- `thirdparty/fastcdr`
- `thirdparty/protobuf`
- `thirdparty/yaml-cpp`
- `thirdparty/glog`
- `thirdparty/gflags`

这些依赖由公共 CMake 管理，所有 Activity 可复用。

#### 第二层：感知算法依赖

- `thirdparty/opencv`
- `thirdparty/tensorrt`
- `thirdparty/cuda`
- `thirdparty/eigen`
- `thirdparty/pcl`

这些依赖只应由相关 Activity 引入，不应无差别暴露给所有模块。

#### 第三层：厂商驱动依赖

- 激光雷达驱动
- 毫米波驱动
- 摄像头 SDK
- INS SDK

这些依赖优先由 `sensor_hub_activity` 局部使用，不扩散到感知、融合、规划节点。

### 历史规划：目标节点划分

下面这一组节点划分是新系统的目标架构规划。当前工程已经先落了 `sensor_hub_activity` 和 `vision_perception_activity`，其余节点仍按该规划继续演进。

新系统按如下 Activity 划分：

1. `sensor_hub_activity`
2. `time_sync_activity`
3. `vision_perception_activity`
4. `lidar_perception_activity`
5. `radar_perception_activity`
6. `fusion_tracking_activity`
7. `planning_control_activity`
8. `health_monitor_activity`
9. `lifecycle_manager_activity`
10. `mode_manager_activity`

### 历史规划：节点职责

#### 1. sensor_hub_activity
**当前实现**

职责：

- 接入多相机、激光雷达、毫米波雷达、组合导航
- 统一封装驱动层输出
- 输出标准化原始传感器消息
- 不做时间同步
- 不做算法处理

输入：

- 硬件驱动、pcap、录像、仿真源

输出：

- `RawCameraFrame`
- `RawLidarFrame`
- `RawRadarFrame`
- `RawInsState`

说明：

- 当前工程中该节点已经落地，主路径使用 `jetson_dmabuf`
- `TimematchActivity` 中的相机采集和雷达采集逻辑属于历史迁移来源
- 后续切换真实设备或仿真数据时，主要修改该节点

#### 2. time_sync_activity
**历史规划**

职责：

- 订阅所有原始传感器数据
- 维护各传感器缓存
- 完成跨模态时间对齐
- 输出同步后的多传感器上下文

输入：

- `RawCameraFrame`
- `RawLidarFrame`
- `RawRadarFrame`
- `RawInsState`

输出：

- `SyncedCameraBundle`
- `SyncedLidarFrame`
- `SyncedRadarFrame`
- `SyncedEgoState`
- `SyncContext`

说明：

- 当前代码中还未形成完整 `time_sync_activity` 运行闭环
- `TimematchActivity` 中的“视频内部匹配”和“点云-视频匹配”逻辑是该节点的历史来源
- 目标状态是不再只输出时间戳映射表，而是输出完整同步帧

#### 3. vision_perception_activity
**当前实现**

职责：

- 订阅同步后的多相机数据
- 接收共享缓冲 token，并通过本机注册机制取回 `dmabuf fd`
- 运行图像检测等子算法
- 输出标准化视觉感知结果

输入：

- `SyncedCameraBundle`，其中图像本体通过 token / dmabuf 在本机共享缓冲中传递
- `SyncedEgoState`
- `ModeCommand`

输出：

- `VisionObjects`
- 预留：`LaneResult`
- 预留：`TrafficLightResult`

说明：

- 当前 `vision_perception_activity` 已按三层结构拆分为：
  - `yolov11/preprocess/`：Jetson/NvBuf/CUDA 前处理
  - `yolov11/`：TensorRT 推理核心
  - `yolov11/postprocess/`：GPU decode / NMS
- `YoloV11Core` 直接吃 device tensor，不再使用 `std::vector<float>` 作为输入中转
- 目标跟踪是节点级可选能力，通过 `VisionTrackingConfig.enable_tracking` 控制；当前接入的跟踪后端是 `bytetrack`
- 后续新增 `yolov8`、`yolov5`、`rf_detr` 时，继续沿用同样的三层结构和节点边界

#### 4. lidar_perception_activity
**历史规划**

职责：

- 订阅同步点云
- 运行点云检测、障碍物、可通行区域等算法
- 输出标准化点云感知结果

输入：

- `SyncedLidarFrame`
- `SyncedEgoState`
- `ModeCommand`

输出：

- `LidarObjects`
- `ObstacleMap`
- `FreeSpace`

说明：

- 当前 `PCDetectAlgActivity` 和 `PCObstacleDetectAlgActivity` 逻辑可在该节点内整合

#### 5. radar_perception_activity
**历史规划**

职责：

- 订阅同步毫米波数据
- 运行毫米波目标处理和必要的雷达侧跟踪
- 输出标准化毫米波目标结果

输入：

- `SyncedRadarFrame`
- `SyncedEgoState`

输出：

- `RadarObjects`

#### 6. fusion_tracking_activity
**历史规划**

职责：

- 订阅视觉、点云、毫米波感知结果
- 完成多源融合和多目标跟踪
- 管理全局目标 ID
- 输出统一环境模型

输入：

- `VisionObjects`
- `LidarObjects`
- `RadarObjects`
- `SyncedEgoState`
- `SyncContext`

输出：

- `FusedTracks`
- `EnvironmentModel`

说明：

- 当前 `FusionAlgActivity` 和 `TrackAlgActivity` 建议合并为一个节点
- 跟踪应以融合后的对象空间为主，而不是仅基于视频时序数据独立存在

#### 7. planning_control_activity
**历史规划**

职责：

- 订阅融合结果、自车状态和模式命令
- 完成场景理解、行为决策、轨迹规划和控制输出

输入：

- `FusedTracks`
- `EnvironmentModel`
- `LaneResult`
- `TrafficLightResult`
- `SyncedEgoState`
- `ModeCommand`

输出：

- `PlanningTrajectory`
- `ControlCommand`

#### 8. health_monitor_activity
**历史规划**

职责：

- 订阅所有节点心跳、状态和运行指标
- 监控延迟、掉帧、资源占用、节点异常
- 输出系统健康报告

输入：

- `ActivityHeartbeat`
- `ActivityStatus`
- `ActivityMetrics`

输出：

- `HealthReport`
- `HealthEvent`

#### 9. lifecycle_manager_activity
**历史规划**

职责：

- 管理所有 Activity 生命周期
- 下发配置、激活、停用、重置和关闭命令
- 替代当前单一的 `RUN/PAUSE/SHUTDOWN`

输入：

- `LifecycleRequest`
- `ActivityStatus`
- `HealthReport`

输出：

- `LifecycleCommand`

推荐生命周期状态：

- `UNCONFIGURED`
- `INACTIVE`
- `ACTIVE`
- `DEGRADED`
- `ERROR`
- `SHUTDOWN`

#### 10. mode_manager_activity
**历史规划**

职责：

- 管理系统运行模式
- 对感知、融合、规划下发模式命令

推荐模式：

- `MANUAL`
- `ASSIST`
- `AUTONOMOUS`
- `SIMULATION`
- `REPLAY`
- `DEGRADED`

输出：

- `ModeCommand`

### 当前实现：数据主链

当前已经落地的图像主链采用共享缓冲 token，不再把内联大图像作为 DDS 主路径。

历史规划中的完整感知链路仍按以下 topic 组织：

```
sensor_hub_activity
  -> /sensors/camera/raw   # 当前实现中这里承载元数据和 token，大图像本体走本机共享缓冲
  -> /sensors/lidar/raw
  -> /sensors/radar/raw
  -> /sensors/ins/raw

time_sync_activity
  <- /sensors/*
  -> /sync/camera_bundle
  -> /sync/lidar_frame
  -> /sync/radar_frame
  -> /sync/ego_state
  -> /sync/context

vision_perception_activity
  <- /sync/camera_bundle
  <- /sync/ego_state
  -> /perception/vision/objects
  -> 预留 /perception/vision/lane
  -> 预留 /perception/vision/traffic_light

lidar_perception_activity
  <- /sync/lidar_frame
  <- /sync/ego_state
  -> /perception/lidar/objects
  -> /perception/lidar/obstacle_map
  -> /perception/lidar/free_space

radar_perception_activity
  <- /sync/radar_frame
  <- /sync/ego_state
  -> /perception/radar/objects

fusion_tracking_activity
  <- /perception/vision/objects
  <- /perception/lidar/objects
  <- /perception/radar/objects
  <- /sync/context
  <- /sync/ego_state
  -> /fusion/tracks
  -> /fusion/environment

planning_control_activity
  <- /fusion/tracks
  <- /fusion/environment
  <- /perception/vision/lane
  <- /perception/vision/traffic_light
  <- /sync/ego_state
  <- /system/mode
  -> /planning/trajectory
  -> /control/command
```

### 新系统目录建议

建议 `new_system/` 下按如下结构组织：

```
new_system/
├── CMakeLists.txt
├── README.md
├── include/
│   └── activity/
│       ├── base/
│       ├── common/
│       ├── sensor_hub/
│       ├── time_sync/
│       ├── vision_perception/
│       ├── lidar_perception/
│       ├── radar_perception/
│       ├── fusion_tracking/
│       ├── planning_control/
│       ├── health_monitor/
│       ├── lifecycle_manager/
│       └── mode_manager/
├── src/
│   └── activity/
│       ├── base/
│       ├── common/
│       ├── sensor_hub/
│       ├── time_sync/
│       ├── vision_perception/
│       ├── lidar_perception/
│       ├── radar_perception/
│       ├── fusion_tracking/
│       ├── planning_control/
│       ├── health_monitor/
│       ├── lifecycle_manager/
│       └── mode_manager/
└── conf/
    ├── activity/
    └── system/
```

设计要求：

- Activity 对外暴露节点边界
- 算法实现放在各 Activity 目录内部
- 新系统不依赖旧 `src/activity/algorithm` 的目录语义
- 公共基类、公共消息适配、工具类统一放在 `base/` 和 `common/`
- `vision_perception/` 下继续按模型拆分子目录，例如 `yolov11/`、`yolov8/`、`yolov5/`、`rf_detr/`
- 每个模型目录内部继续按 `preprocess / core / postprocess` 分层，不允许把实现平铺到 Activity 根目录

### 配置规范

每个 Activity 使用一个主配置文件，建议结构统一：

```
class_name: "VisionPerceptionActivity"
activiry_conf {
    conf_file_path: "conf/activity/vision_perception.cfg"
    node_conf {
        name: "vision_perception"
        domain_Id: 1
        comm_type: SHM
        segment_size: 200000000
        white_list: ""
    }
}
```

每个 `conf/activity/*.cfg` 内建议分为以下几个逻辑区：

- `runtime_conf`
- `topic_conf`
- `algorithm_conf`
- `health_conf`
- `debug_conf`

推荐字段：

#### runtime_conf

- 线程数
- 队列长度
- 日志级别
- 是否启用 profiling

#### topic_conf

- 订阅 topic
- 发布 topic
- service topic
- 生命周期和模式 topic

#### algorithm_conf

- 模型路径
- 阈值
- batch size
- camera/lidar/radar 标定参数
- 子算法使能开关

#### health_conf

- 心跳周期
- 超时阈值
- 降级策略

#### debug_conf

- 是否保存中间结果
- 是否落盘图片/点云
- 调试输出目录

### 消息设计原则

当前系统中 `CAlgResult` 承担了过多语义，不适合长期维护。重构后建议使用“通用 Header + 明确业务消息”的方式。

统一消息头建议包含：

- `seq`
- `timestamp_sensor`
- `timestamp_recv`
- `timestamp_sync`
- `frame_id`
- `sensor_id`
- `source_node`
- `status`

建议消息层次：

#### 原始层

- `RawCameraFrame`
- `RawLidarFrame`
- `RawRadarFrame`
- `RawInsState`

#### 同步层

- `SyncedCameraBundle`
- `SyncedLidarFrame`
- `SyncedRadarFrame`
- `SyncedEgoState`
- `SyncContext`

#### 感知层

- `VisionObjects`
- `LaneResult`
- `TrafficLightResult`
- `LidarObjects`
- `ObstacleMap`
- `FreeSpace`
- `RadarObjects`

#### 融合层

- `FusedTracks`
- `EnvironmentModel`

#### 规划控制层

- `PlanningTrajectory`
- `ControlCommand`

#### 运维层

- `ActivityHeartbeat`
- `ActivityStatus`
- `ActivityMetrics`
- `HealthReport`
- `LifecycleCommand`
- `ModeCommand`

### DDS Topic 与 QoS 规范

建议统一 topic 命名：

- `/sensors/camera/raw`
- `/sensors/lidar/raw`
- `/sensors/radar/raw`
- `/sensors/ins/raw`
- `/sync/camera_bundle`
- `/sync/lidar_frame`
- `/sync/radar_frame`
- `/sync/ego_state`
- `/sync/context`
- `/perception/vision/objects`
- `/perception/vision/lane`
- `/perception/vision/traffic_light`
- `/perception/lidar/objects`
- `/perception/lidar/obstacle_map`
- `/perception/lidar/free_space`
- `/perception/radar/objects`
- `/fusion/tracks`
- `/fusion/environment`
- `/planning/trajectory`
- `/control/command`
- `/system/health`
- `/system/lifecycle`
- `/system/mode`
- `/sensors/camera/raw`：当前主路径建议承载相机元数据与共享缓冲 token，不承载大图像 payload

QoS 建议：

- 原始大数据流：`best_effort + keep_last`
- 感知结果：`reliable + keep_last`
- 控制命令：`reliable + keep_last(1)`
- 生命周期与模式：`reliable + transient_local`
- 健康状态：`reliable`

### Activity 基类升级建议

当前 `ActivityBase` 只有 `Init / Start / PauseClear / Clear`，不足以支撑新系统。建议升级为显式生命周期接口：

- `OnConfigure()`
- `OnActivate()`
- `OnDeactivate()`
- `OnReset()`
- `OnShutdown()`

并补齐以下公共能力：

- 统一心跳上报
- 统一状态上报
- 统一线程注册与回收
- 统一异常处理
- 统一参数加载
- 统一模式命令接入

### 历史规划：迁移策略

建议分阶段迁移，而不是一次性替换旧系统。

#### 阶段 1：冻结接口规范
**历史规划**

产出：

- 新系统目录规范
- topic 命名规范
- 消息分层规范
- conf 模板规范
- 生命周期状态机规范

#### 阶段 2：先拆采集与同步
**历史规划**

工作：

- 从当前 `TimematchActivity` 拆出采集逻辑到 `sensor_hub_activity`
- 保留同步逻辑到 `time_sync_activity`

原因：

- 这是当前耦合最严重的部分
- 先拆这里，后续所有感知节点边界才会清楚

#### 阶段 3：改单模态感知节点
**当前实现 + 历史规划**

工作：

- `VideoDetectActivity` -> `vision_perception_activity`
- `PCDetectAlgActivity` -> `lidar_perception_activity`
- `RadarAlgActivity` -> `radar_perception_activity`

原则：

- 先保持算法实现不变
- 先统一输入输出消息和配置格式
- `vision_perception_activity` 内部按 `yolov11 / yolov8 / yolov5 / rf_detr` 分目录演进，优先保持 `preprocess / core / postprocess` 三层边界
- 跟踪模块作为 `vision_perception_activity` 的可选后处理层，通过配置开关决定是否启用，当前先用 `bytetrack` 适配器承接
- Jetson 图像输入优先走共享缓冲和 `dmabuf`，不回退到内联大图像作为主路径

#### 阶段 4：改融合和跟踪
**历史规划**

工作：

- `FusionAlgActivity` 与 `TrackAlgActivity` 合并为 `fusion_tracking_activity`

原则：

- 融合和跟踪共享统一对象空间
- 不再让视频跟踪成为独立旁路

#### 阶段 5：改规划与系统管理
**历史规划**

工作：

- `PlanAlgActivity` 迁移为 `planning_control_activity`
- 新增 `health_monitor_activity`
- 新增 `lifecycle_manager_activity`
- 新增 `mode_manager_activity`

### 历史规划：兼容策略

建议在迁移期保留双轨：

- 旧 topic 继续存在
- 新 topic 并行发布
- 增加一个过渡适配层，用于旧消息与新消息互转

这样可以避免一次性全链路替换带来的联调风险。

### 当前实现：重构优先级

建议优先顺序如下：

1. 建立 `new_system/` 目录并冻结结构
2. 先完成 `sensor_hub_activity`
3. 再完成 `time_sync_activity`
4. 再推进 `vision/lidar/radar perception`
5. 最后落地 `fusion_tracking` 和 `planning_control`

### 结论

这次重构的关键不是替换 FastDDS，也不是简单改目录，而是明确系统边界：

- 采集与同步分离
- 单模态感知与融合分离
- 算法实现归属到 Activity 内部
- 生命周期、模式、健康管理从业务节点中抽离

按照上述结构落地后，系统会更适合后续做：

- 多车平台适配
- 仿真与实车切换
- 节点级独立调试
- 算法替换
- 线上健康管理和降级控制


## Activity
所有activity继承ActivityBase，需实现以下几个函数
* bool Init()   - 为Activity解析config_file_path文件内容，比如：初始化私有reader和writer
* void Start()  - 为Activity接收到master的RUN命令后执行的操作，例如：初始化算法模块对象，创建线程
* PauseClear()  - 为Activity接收到master的PAUSE命令后执行的操作
* Clear()       - 为Activity接收到master的SHUTDOWN命令后执行的操作

两种方式编写/运行activity  
1. 实现main函数  
2. 生成activity动态库，使用activity_exec启动  

### main函数实现
activity示例如下，其他示例可见src/module/test中
```
class ActivityTest : public ActivityBase
{
public:
    ActivityTest() {};
    ~ActivityTest();

protected:
    virtual bool Init() override;
    virtual void Start() override;

    static void ProcessThread(ActivityTest* activity);

private:
    std::thread thread_;
};

bool ActivityTest::Init()
{
    TINFO << "ActivityTest Init()";
    return true;
}

ActivityTest::~ActivityTest()
{
    if (thread_.joinable())
    {
        thread_.join();
    }
}

void ActivityTest::Start()
{
    TINFO << "**********************";
    thread_ = std::thread(&ActivityTest::ProcessThread, this);
}

void ActivityTest::ProcessThread(ActivityTest* activity)
{
    while (activity->is_running_.load())
    {
        TINFO << "ActivityTest Process() ...";
        std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    }
}

int main()
{
    std::string activity_info_path = GetAbsolutePath(WorkRoot(), "src/module/test/conf/activity0.conf");
    ActivityInfo activity_info;
    GetProtoFromFile(activity_info_path, &activity_info);

    SetName("ActivityTest0");

    ActivityTest0* activity = new ActivityTest0();
    activity->Initialize(activity_info);
    activity->Run();
    delete activity;
    return 0;
}

```
**关闭**  
使用以上方式，最好使用master节点发送shutdown指令关闭  

### activity_exec
activity_exec可通过命令行的方式加载activity对应的动态库，并运行。使用方法如下：  
1. 配置文件
```
module_config
{
    module_library: "output/test/module/lib/libactivity0.so"
    activity_info
    {
        class_name: "ActivityTest0"
        activiry_conf
        {
            conf_file_path: ""
            node_conf
            {
                name: "activitytest0"
                domain_Id: 80
                comm_type: UDP
                segment_size: 100000
                white_list: "172.17.0.2"
            }
        }
    }
}
```
> 详细内容见上dag_config节
>
> 配置文件的存储路径 工程目录/conf/
>
> 可为不同模块设置不同的存储目录，但建议存储在conf/下


2. 编写activity类  
继承ActivityBase类，并实现相应的虚函数(同上)，此外，需要在类定义后加上宏函数  
```
REGISTER_ACTIVITY(ClassName)
```
如下示例
```
class ActivityTest : public ActivityBase
{
public:
    ...
protected:
    ...
};
REGISTER_ACTIVITY(ActivityTest)
```

3. 编写CMakeLists.txt文件  
编写CMakeLists.txt文件，生成activity的动态库

4. 执行  
activity_exec所在路径output/bin/
```
./activity_exec -c 配置文件路径
```

5. 关闭  
可使用ctrl+c将进程关闭，或者master发送指令关闭
