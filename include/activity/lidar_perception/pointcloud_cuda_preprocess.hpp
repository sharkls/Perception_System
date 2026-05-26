#ifndef NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_POINTCLOUD_CUDA_PREPROCESS_HPP
#define NEW_SYSTEM_ACTIVITY_LIDAR_PERCEPTION_POINTCLOUD_CUDA_PREPROCESS_HPP

#include <cstddef>
#include <cstdint>

#include <cuda_runtime.h>

namespace newsys
{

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
                                           cudaStream_t stream);

cudaError_t LaunchCenterPointFilterKernel(const float* input_points,
                                          uint32_t point_count,
                                          uint32_t point_dim,
                                          uint32_t max_output_points,
                                          float* output_points,
                                          uint32_t* counters,
                                          cudaStream_t stream);

}  // namespace newsys

#endif
