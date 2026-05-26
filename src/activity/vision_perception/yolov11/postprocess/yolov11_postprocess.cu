#include "activity/vision_perception/yolov11/postprocess/yolov11_postprocess.hpp"

#include <algorithm>
#include <iostream>
#include <numeric>

#include <thrust/copy.h>
#include <thrust/device_ptr.h>
#include <thrust/sort.h>

namespace newsys
{

namespace
{

using DeviceDetection = newsys::YoloV11Postprocessor::DeviceDetection;

__device__ inline float CalculateIoUDevice(const DeviceDetection& lhs, const DeviceDetection& rhs)
{
    const float x1 = fmaxf(lhs.x1, rhs.x1);
    const float y1 = fmaxf(lhs.y1, rhs.y1);
    const float x2 = fminf(lhs.x2, rhs.x2);
    const float y2 = fminf(lhs.y2, rhs.y2);
    const float w = fmaxf(0.0f, x2 - x1);
    const float h = fmaxf(0.0f, y2 - y1);
    const float inter = w * h;
    const float area_l = fmaxf(0.0f, lhs.x2 - lhs.x1) * fmaxf(0.0f, lhs.y2 - lhs.y1);
    const float area_r = fmaxf(0.0f, rhs.x2 - rhs.x1) * fmaxf(0.0f, rhs.y2 - rhs.y1);
    return inter / (area_l + area_r - inter + 1e-16f);
}

struct ScoreDesc
{
    __host__ __device__ bool operator()(const DeviceDetection& lhs, const DeviceDetection& rhs) const
    {
        return lhs.score > rhs.score;
    }
};

struct KeepFlag
{
    __host__ __device__ bool operator()(const int flag) const
    {
        return flag != 0;
    }
};

__global__ void DecodeKernel(const float* raw_output,
                             int feature_dim,
                             int num_anchors,
                             int num_classes,
                             float ratio,
                             int pad_x,
                             int pad_y,
                             float score_threshold,
                             DeviceDetection* detections,
                             int* valid_flags)
{
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_anchors)
    {
        return;
    }

    const size_t base = static_cast<size_t>(idx) * static_cast<size_t>(feature_dim);
    const float cx = raw_output[base + 0];
    const float cy = raw_output[base + 1];
    const float w = raw_output[base + 2];
    const float h = raw_output[base + 3];

    float max_conf = 0.0f;
    int class_id = -1;
    for (int c = 0; c < num_classes; ++c)
    {
        const float conf = raw_output[base + 4 + c];
        if (conf > max_conf)
        {
            max_conf = conf;
            class_id = c;
        }
    }

    if (max_conf < score_threshold)
    {
        valid_flags[idx] = 0;
        return;
    }

    DeviceDetection det;
    det.x1 = (cx - w * 0.5f - static_cast<float>(pad_x)) / ratio;
    det.y1 = (cy - h * 0.5f - static_cast<float>(pad_y)) / ratio;
    det.x2 = (cx + w * 0.5f - static_cast<float>(pad_x)) / ratio;
    det.y2 = (cy + h * 0.5f - static_cast<float>(pad_y)) / ratio;
    det.score = max_conf;
    det.class_id = class_id;
    detections[idx] = det;
    valid_flags[idx] = 1;
}

__global__ void NmsKernel(const DeviceDetection* detections,
                          int count,
                          float iou_threshold,
                          int* keep_flags)
{
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= count)
    {
        return;
    }

    const DeviceDetection current = detections[idx];
    int keep = 1;
    for (int i = 0; i < idx; ++i)
    {
        const DeviceDetection prev = detections[i];
        if (prev.class_id == current.class_id && CalculateIoUDevice(prev, current) > iou_threshold)
        {
            keep = 0;
            break;
        }
    }
    keep_flags[idx] = keep;
}

}  // namespace

bool YoloV11Postprocessor::Init(uint32_t num_classes,
                                float score_threshold,
                                float iou_threshold)
{
    num_classes_ = num_classes;
    score_threshold_ = score_threshold;
    iou_threshold_ = iou_threshold;
    return true;
}

std::vector<VisionDetection> YoloV11Postprocessor::Decode(const YoloV11DeviceTensor& raw_output,
                                                          const YoloV11PreprocessMeta& meta,
                                                          const nvinfer1::Dims& output_shape) const
{
    std::vector<VisionDetection> detections;
    if (raw_output.device_ptr == nullptr || raw_output.elements == 0)
    {
        return detections;
    }
    if (output_shape.nbDims < 3)
    {
        std::cerr << "[vision][yolov11][postprocess] unexpected output dims\n";
        return detections;
    }

    const int dim1 = output_shape.d[1];
    const int dim2 = output_shape.d[2];
    if (dim1 <= 4 || dim2 <= 0)
    {
        std::cerr << "[vision][yolov11][postprocess] invalid output shape values\n";
        return detections;
    }

    const bool feature_first = dim1 < dim2;
    const int feature_dim = feature_first ? dim1 : dim2;
    const int num_anchors = feature_first ? dim2 : dim1;
    const int classes = num_classes_ > 0 ? static_cast<int>(num_classes_) : std::max(0, feature_dim - 4);

    DeviceDetection* d_candidates = nullptr;
    DeviceDetection* d_filtered = nullptr;
    int* d_valid_flags = nullptr;
    int* d_keep_flags = nullptr;
    if (cudaMalloc(&d_candidates, static_cast<size_t>(num_anchors) * sizeof(DeviceDetection)) != cudaSuccess ||
        cudaMalloc(&d_filtered, static_cast<size_t>(num_anchors) * sizeof(DeviceDetection)) != cudaSuccess ||
        cudaMalloc(&d_valid_flags, static_cast<size_t>(num_anchors) * sizeof(int)) != cudaSuccess ||
        cudaMalloc(&d_keep_flags, static_cast<size_t>(num_anchors) * sizeof(int)) != cudaSuccess)
    {
        std::cerr << "[vision][yolov11][postprocess] cudaMalloc failed\n";
        cudaFree(d_candidates);
        cudaFree(d_filtered);
        cudaFree(d_valid_flags);
        cudaFree(d_keep_flags);
        return detections;
    }

    if (feature_first)
    {
        // raw_output layout already is [feature_dim, num_anchors]
    }
    else
    {
        // common YOLO export layout still handled by the kernel through contiguous base indexing
    }

    const int threads = 256;
    const int blocks = (num_anchors + threads - 1) / threads;
    DecodeKernel<<<blocks, threads, 0, raw_output.stream>>>(
        raw_output.device_ptr,
        feature_dim,
        num_anchors,
        classes,
        meta.ratio,
        meta.pad_x,
        meta.pad_y,
        score_threshold_,
        d_candidates,
        d_valid_flags);

    auto d_candidates_ptr = thrust::device_pointer_cast(d_candidates);
    auto d_filtered_ptr = thrust::device_pointer_cast(d_filtered);
    auto d_valid_ptr = thrust::device_pointer_cast(d_valid_flags);
    auto filtered_end = thrust::copy_if(
        thrust::cuda::par.on(raw_output.stream),
        d_candidates_ptr,
        d_candidates_ptr + num_anchors,
        d_valid_ptr,
        d_filtered_ptr,
        KeepFlag{});
    const int filtered_count = static_cast<int>(filtered_end - d_filtered_ptr);
    if (filtered_count <= 0)
    {
        cudaFree(d_candidates);
        cudaFree(d_filtered);
        cudaFree(d_valid_flags);
        cudaFree(d_keep_flags);
        return detections;
    }

    thrust::sort(thrust::cuda::par.on(raw_output.stream), d_filtered_ptr, d_filtered_ptr + filtered_count, ScoreDesc{});

    const int nms_blocks = (filtered_count + threads - 1) / threads;
    NmsKernel<<<nms_blocks, threads, 0, raw_output.stream>>>(d_filtered, filtered_count, iou_threshold_, d_keep_flags);

    auto d_keep_ptr = thrust::device_pointer_cast(d_keep_flags);
    auto kept_end = thrust::copy_if(
        thrust::cuda::par.on(raw_output.stream),
        d_filtered_ptr,
        d_filtered_ptr + filtered_count,
        d_keep_ptr,
        d_candidates_ptr,
        KeepFlag{});
    const int kept_count = static_cast<int>(kept_end - d_candidates_ptr);
    if (kept_count <= 0)
    {
        cudaFree(d_candidates);
        cudaFree(d_filtered);
        cudaFree(d_valid_flags);
        cudaFree(d_keep_flags);
        return detections;
    }

    std::vector<DeviceDetection> host_kept(static_cast<size_t>(kept_count));
    if (cudaMemcpyAsync(host_kept.data(),
                        d_candidates,
                        static_cast<size_t>(kept_count) * sizeof(DeviceDetection),
                        cudaMemcpyDeviceToHost,
                        raw_output.stream) != cudaSuccess ||
        cudaStreamSynchronize(raw_output.stream) != cudaSuccess)
    {
        std::cerr << "[vision][yolov11][postprocess] cudaMemcpy D2H failed\n";
        cudaFree(d_candidates);
        cudaFree(d_filtered);
        cudaFree(d_valid_flags);
        cudaFree(d_keep_flags);
        return detections;
    }

    detections.reserve(host_kept.size());
    for (const auto& det : host_kept)
    {
        VisionDetection vision_det;
        vision_det.bbox_xyxy = {det.x1, det.y1, det.x2, det.y2};
        vision_det.score = det.score;
        vision_det.class_id = det.class_id;
        detections.push_back(std::move(vision_det));
    }

    cudaFree(d_candidates);
    cudaFree(d_filtered);
    cudaFree(d_valid_flags);
    cudaFree(d_keep_flags);
    return detections;
}

}  // namespace newsys
