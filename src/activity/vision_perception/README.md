# vision_perception_activity

该目录承载视觉感知节点的实现。

## 当前实际结构

- `vision_perception_activity.cpp`
  节点外壳，负责配置解析、DDS 通信、共享缓冲接入、算法调度
- `ckpt/`
  模型文件、ONNX 转 engine 脚本
- `yolov11/`
  当前已接入的 YOLOv11 实现
- `yolov8/`
  预留的 YOLOv8 实现目录
- `yolov5/`
  预留的 YOLOv5 实现目录
- `rf_detr/`
  预留的 RF-DETR 实现目录

## YOLOv11 当前分层

YOLOv11 现在已经拆成三层，后续维护按这个边界推进：

- `yolov11/preprocess/`
  Jetson/NvBuf/CUDA 前处理，输入是 `NvBufSurface` 和 `dmabuf fd`
- `yolov11/`
  TensorRT 推理核心，只吃 device tensor，不再吃 `std::vector<float>`
- `yolov11/postprocess/`
  GPU 侧 decode 和 NMS，最终只把少量结果回传到 host

## 共享缓冲链路

当前视觉节点不再把内联图像作为主路径，图像输入链路为：

`sensor_hub -> time_sync(/time_sync/context) -> vision_perception -> NvBufSurface -> CUDA -> TensorRT -> GPU decode/NMS`

检测/跟踪后的结果会通过 `VisionObjects` 继续下游发布，目标 ID 使用 `track_id` 字段承载。

对应约束如下：

- `sensor_hub` 通过共享 batch topic 发布 `CTimeMatchSrcData`
- `sensor_hub` 新链路通过 `/sensor_hub/camera/sync_frame` 发布 `CSyncSensorFrameData`
- `time_sync` 读取相机/激光雷达同步帧后，通过 `/time_sync/context` 分发带统一时间上下文的 `CSyncSensorFrameData`
- `CSyncSensorFrameData.camera_batch.vecCameraFrames` 可容纳单相机或多相机数据
- `vision_perception` 对 batch 中的每一路相机数据分别做 token 恢复和推理，优先使用消息内携带的 `strRegistrySocketPath`
- `YoloV11Core` 只负责 device tensor 到 raw output
- 后处理和 NMS 不再在 OpenCV/CPU 上做
- 跟踪模块是节点级可选能力，由 `tracking.enable_tracking` 控制；开启后先接当前 `bytetrack` 适配器，再发布 `VisionObjects`

## 配置

`VisionPerceptionConfig` 中当前有效的关键字段：

- `detector_type`
- `model_root`
- `model_path`
- `batch_size`
- `score_threshold`
- `num_classes`
- `input_size`
- `tracking.enable_tracking`
- `tracking.tracker_type`
- `tracking.tracker_buffer_size`
- `tracking.frame_rate`
- `tracking.track_high_thresh`
- `tracking.track_low_thresh`
- `tracking.match_thresh`
- `tracking.new_track_thresh`
- `tracking.class_history_len`
- `local_buffer.enable_local_buffer`
- `local_buffer.registry_socket_path`
- `topic.camera_batch_subscribe_topic`
  当前推荐配置为 `/time_sync/context`

当前跟踪模块是可选的，`tracking.enable_tracking` 为 `true` 时，节点会在检测结果后串接跟踪器；当前已接入的跟踪器类型是 `bytetrack`。

## 维护原则

- Activity 负责节点生命周期和输入输出
- 算法目录负责模型加载、前处理、推理、后处理
- 不把具体模型实现堆在 `vision_perception_activity.cpp` 中
- 后续新增 `yolov8`、`yolov5`、`rf_detr` 时，继续沿用同样的三层结构
