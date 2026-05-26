#include "activity/lidar_perception/pointcloud_cuda_preprocess.hpp"

#include <cmath>

namespace newsys
{

namespace
{

__global__ void PointPillarsFilterKernel(const float* input_points,
                                         uint32_t point_count,
                                         uint32_t point_dim,
                                         uint32_t max_output_points,
                                         float min_x,
                                         float max_x,
                                         float min_y,
                                         float max_y,
                                         float min_z,
                                         float max_z,
                                         float* output_points,
                                         uint32_t* counters)
{
    const uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= point_count)
    {
        return;
    }

    const std::size_t offset = static_cast<std::size_t>(idx) * point_dim;
    const float x = input_points[offset + 0];
    const float y = input_points[offset + 1];
    const float z = input_points[offset + 2];
    float intensity = input_points[offset + 3];

    if (!isfinite(x) || !isfinite(y) || !isfinite(z) || !isfinite(intensity))
    {
        atomicAdd(&counters[1], 1U);
        return;
    }

    if (x < min_x || x > max_x || y < min_y || y > max_y || z < min_z || z > max_z)
    {
        atomicAdd(&counters[2], 1U);
        return;
    }

    if (intensity < 0.0F)
    {
        intensity = 0.0F;
    }

    const uint32_t out_idx = atomicAdd(&counters[0], 1U);
    if (out_idx >= max_output_points)
    {
        return;
    }

    const std::size_t out_offset = static_cast<std::size_t>(out_idx) * 4U;
    output_points[out_offset + 0] = x;
    output_points[out_offset + 1] = y;
    output_points[out_offset + 2] = z;
    output_points[out_offset + 3] = intensity;
}

__global__ void CenterPointFilterKernel(const float* input_points,
                                        uint32_t point_count,
                                        uint32_t point_dim,
                                        uint32_t max_output_points,
                                        float* output_points,
                                        uint32_t* counters)
{
    const uint32_t idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= point_count)
    {
        return;
    }

    const std::size_t offset = static_cast<std::size_t>(idx) * point_dim;
    const float x = input_points[offset + 0];
    const float y = input_points[offset + 1];
    const float z = input_points[offset + 2];
    const float intensity = input_points[offset + 3];
    const float aux = point_dim >= 5U ? input_points[offset + 4] : 0.0F;

    if (!isfinite(x) || !isfinite(y) || !isfinite(z) || !isfinite(intensity) || !isfinite(aux))
    {
        atomicAdd(&counters[1], 1U);
        return;
    }

    const uint32_t out_idx = atomicAdd(&counters[0], 1U);
    if (out_idx >= max_output_points)
    {
        return;
    }

    const std::size_t out_offset = static_cast<std::size_t>(out_idx) * 5U;
    output_points[out_offset + 0] = x;
    output_points[out_offset + 1] = y;
    output_points[out_offset + 2] = z;
    output_points[out_offset + 3] = intensity;
    output_points[out_offset + 4] = aux;
}

}  // namespace

cudaError_t LaunchPointPillarsFilterKernel(const float* input_points,
                                           uint32_t point_count,
                                           uint32_t point_dim,
                                           uint32_t max_output_points,
                                           float min_x,
                                           float max_x,
                                           float min_y,
                                           float max_y,
                                           float min_z,
                                           float max_z,
                                           float* output_points,
                                           uint32_t* counters,
                                           cudaStream_t stream)
{
    const dim3 threads(256);
    const dim3 blocks((point_count + threads.x - 1U) / threads.x);
    PointPillarsFilterKernel<<<blocks, threads, 0, stream>>>(
        input_points, point_count, point_dim, max_output_points,
        min_x, max_x, min_y, max_y, min_z, max_z,
        output_points, counters);
    return cudaGetLastError();
}

cudaError_t LaunchCenterPointFilterKernel(const float* input_points,
                                          uint32_t point_count,
                                          uint32_t point_dim,
                                          uint32_t max_output_points,
                                          float* output_points,
                                          uint32_t* counters,
                                          cudaStream_t stream)
{
    const dim3 threads(256);
    const dim3 blocks((point_count + threads.x - 1U) / threads.x);
    CenterPointFilterKernel<<<blocks, threads, 0, stream>>>(
        input_points, point_count, point_dim, max_output_points,
        output_points, counters);
    return cudaGetLastError();
}

}  // namespace newsys
