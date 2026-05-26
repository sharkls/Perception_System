add_executable(dmabuf_probe
    dmabuf_probe.cpp
)

target_include_directories(dmabuf_probe PRIVATE
    ${PROJECT_SOURCE_DIR}/include
)

add_executable(dmabuf_cuda_egl_probe
    dmabuf_cuda_egl_probe.cpp
)

target_include_directories(dmabuf_cuda_egl_probe PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    /usr/local/cuda/include
    /usr/include/libdrm
)

target_link_libraries(dmabuf_cuda_egl_probe PRIVATE
    Threads::Threads
    EGL
    drm
    cuda
)

add_executable(dmabuf_drm_probe
    dmabuf_drm_probe.cpp
)

target_include_directories(dmabuf_drm_probe PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    /usr/include/libdrm
)

target_link_libraries(dmabuf_drm_probe PRIVATE
    Threads::Threads
    drm
)

add_executable(dmabuf_nvbufsurface_cuda_probe
    dmabuf_nvbufsurface_cuda_probe.cpp
    /usr/src/jetson_multimedia_api/samples/common/classes/NvBufSurface.cpp
)

target_include_directories(dmabuf_nvbufsurface_cuda_probe PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    /usr/local/cuda/include
    /usr/src/jetson_multimedia_api/include
    /usr/include
    /usr/include/aarch64-linux-gnu
    /usr/src/nvidia/graphics_demos/include
)

target_link_directories(dmabuf_nvbufsurface_cuda_probe PRIVATE
    /usr/lib/aarch64-linux-gnu/tegra
    /usr/lib/aarch64-linux-gnu/tegra-egl
)

target_link_libraries(dmabuf_nvbufsurface_cuda_probe PRIVATE
    Threads::Threads
    EGL
    cuda
    nvbufsurface
    nvbufsurftransform
)

add_executable(v4l2_dmabuf_nvmm_probe
    v4l2_dmabuf_nvmm_probe.cpp
    /usr/src/jetson_multimedia_api/samples/common/classes/NvBufSurface.cpp
)

target_include_directories(v4l2_dmabuf_nvmm_probe PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    /usr/local/cuda/include
    /usr/src/jetson_multimedia_api/include
    /usr/include
    /usr/include/aarch64-linux-gnu
    /usr/src/nvidia/graphics_demos/include
)

target_link_directories(v4l2_dmabuf_nvmm_probe PRIVATE
    /usr/lib/aarch64-linux-gnu/tegra
    /usr/lib/aarch64-linux-gnu/tegra-egl
)

target_link_libraries(v4l2_dmabuf_nvmm_probe PRIVATE
    Threads::Threads
    EGL
    cuda
    nvbufsurface
    nvbufsurftransform
)

add_executable(lidar_objects_probe
    lidar_objects_probe.cpp
)

target_include_directories(lidar_objects_probe PRIVATE
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data
)

target_link_libraries(lidar_objects_probe PRIVATE
    Threads::Threads
    newsys_fastdds_api
    fastddsser
)
