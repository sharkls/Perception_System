ns_add_activity(sensor_hub_activity
    SOURCES
        sensor_hub_activity.cpp
        camera/camera_source.cpp
        lidar/rs_lidar_source.cpp
        /usr/src/jetson_multimedia_api/samples/common/classes/NvBufSurface.cpp
    LINK_LIBS thirdparty_fastdds thirdparty_yamlcpp fastddsser_sync
)

target_include_directories(sensor_hub_activity PRIVATE
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data_sync
    /usr/src/jetson_multimedia_api/include
    ${PROJECT_SOURCE_DIR}/src/activity/sensor_hub/rs_driver/src
)

target_compile_definitions(sensor_hub_activity PRIVATE
    DISABLE_PCAP_PARSE
    ENABLE_DIFOP_PARSE
)

target_link_directories(sensor_hub_activity PRIVATE
    /usr/lib/aarch64-linux-gnu/tegra
    /usr/lib/aarch64-linux-gnu/tegra-egl
)

target_link_libraries(sensor_hub_activity PRIVATE
    EGL
    cuda
    nvbufsurface
    nvbufsurftransform
)
