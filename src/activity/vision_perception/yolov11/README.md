# yolov11

该目录承载当前已经接入的 YOLOv11 视觉检测实现。

## 当前分层

- `preprocess/`
  Jetson/NvBuf/CUDA 前处理，负责把 `NvBufSurface` 转成 device tensor
- `yolov11_core.cpp/.hpp`
  TensorRT 推理核心，只负责 device tensor 到 raw output
- `postprocess/`
  GPU 侧 decode 和 NMS，输出最终 `VisionDetection`
- `Inference/`
  旧工程的 YOLOv11 代码，保留作迁移参考，不作为当前主链路
- `Preprocess/`
  旧工程的预处理代码，保留作迁移参考
- `Postprocess/`
  旧工程的跟踪代码和遗留实现，保留作迁移参考

## 当前主链路

`NvBufSurface -> CUDA 前处理 -> device tensor -> TensorRT -> GPU decode/NMS -> VisionDetections`

如果 `vision_perception.cfg` 中启用了 `tracking.enable_tracking`，那么 `vision_perception_activity` 会在这条检测链后追加一个独立的跟踪适配层。当前跟踪是节点级可选能力，不属于 `yolov11_core` 的职责范围。

跟踪结果不会塞回 `yolov11_core`，而是由 `vision_perception_activity` 转成 `VisionObjects` 继续下游发布，`track_id` 作为标准输出字段保留。

## 约束

- 不再通过 `std::vector<float>` 承载图像输入
- 不再把 OpenCV CPU 预处理作为主路径
- 不再把 raw output 解码和 NMS 放在 CPU 侧
- 不把跟踪逻辑塞进 `yolov11_core`，跟踪开关由节点配置控制
- ByteTrack 后端按“检测关联 / 轨迹生命周期 / 输出格式”拆分，后续可替换成 legacy ByteTrack 或其他 tracker
- 后续更换模型时，优先改 `preprocess/`、`postprocess/`，尽量不动 `yolov11_core`

## 旧代码处理方式

`Inference/`、`Preprocess/`、`Postprocess/` 中的旧代码保留作参考，后续如果需要迁移其中的算法逻辑，再按“核心推理、前处理、后处理”三个子模块逐步抽离，不直接把旧工程壳一起带入新架构。
