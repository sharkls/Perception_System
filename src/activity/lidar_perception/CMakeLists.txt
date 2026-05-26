ns_add_activity(lidar_perception_activity
    SOURCES lidar_perception_activity.cpp
        pointpillar/pointpillars_adapter.cpp
        centerpoint/centerpoint_adapter.cpp
        Patchwork++/patchworkpp_ground_filter.cpp
        pointcloud_cuda_preprocess.cu
        Patchwork++/patchworkpp/src/plane_fit.cpp
        Patchwork++/patchworkpp/src/patchworkpp.cpp
    LINK_LIBS thirdparty_fastdds thirdparty_yamlcpp thirdparty_pcl thirdparty_cuda thirdparty_tensorrt fastddsser_sync
)

# Local algorithm roots kept side-by-side for future extension:
# - pointpillar/
# - centerpoint/

target_include_directories(lidar_perception_activity PRIVATE
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data_sync
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data
    /usr/local/cuda-11.4/targets/aarch64-linux/include
    ${PROJECT_SOURCE_DIR}/submodules/thirdparty/3DSparseConvolution/libspconv/include
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/Patchwork++
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/Patchwork++/patchworkpp/include
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/pointpillar
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/pointpillar/pointpillar
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/pointpillar/common
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/centerpoint/common
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/centerpoint/centerpoint
    ${PROJECT_SOURCE_DIR}/submodules/thirdparty/eigen/include/eigen3
)

file(GLOB POINTPILLAR_CORE_SRC
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/pointpillar/pointpillar/*.cpp
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/pointpillar/pointpillar/*.cu
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/pointpillar/common/tensor.cu
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/pointpillar/common/tensorrt.cpp
)

file(GLOB CENTERPOINT_CORE_SRC
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/centerpoint/centerpoint/*.cpp
    ${PROJECT_SOURCE_DIR}/src/activity/lidar_perception/centerpoint/centerpoint/*.cu
)
list(FILTER POINTPILLAR_CORE_SRC EXCLUDE REGEX ".*/main\\.cpp$")
list(FILTER CENTERPOINT_CORE_SRC EXCLUDE REGEX ".*/main\\.cpp$")
list(FILTER CENTERPOINT_CORE_SRC EXCLUDE REGEX ".*/tensorrt\\.cpp$")

target_sources(lidar_perception_activity PRIVATE ${POINTPILLAR_CORE_SRC})
target_sources(lidar_perception_activity PRIVATE ${CENTERPOINT_CORE_SRC})

target_link_directories(lidar_perception_activity PRIVATE
    /usr/local/cuda-11.4/targets/aarch64-linux/lib
)

target_link_libraries(lidar_perception_activity PRIVATE
    nvonnxparser
    nvinfer
    nvinfer_plugin
    cudart
    cuda
    ${PROJECT_SOURCE_DIR}/submodules/thirdparty/3DSparseConvolution/libspconv/lib/aarch64_cuda11.4/libspconv.so
)
