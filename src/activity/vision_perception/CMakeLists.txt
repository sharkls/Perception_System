ns_add_activity(vision_perception_activity
    SOURCES
        vision_perception_activity.cpp
        detector_factory.cpp
        tracking/tracker_factory.cpp
        tracking/bytetrack_tracker.cpp
        tracking/bytetrack/bytetrack_output.cpp
        yolov11/Postprocess/BaseTrack.cpp
        yolov11/Postprocess/BYTETracker.cpp
        yolov11/Postprocess/KalmanFilterXYAH.cpp
        yolov11/Postprocess/Matching.cpp
        yolov11/Postprocess/STrack.cpp
        yolov11/yolov11_core.cpp
        yolov11/yolov11_detector.cpp
    LINK_LIBS thirdparty_fastdds thirdparty_yamlcpp thirdparty_opencv thirdparty_tensorrt thirdparty_eigen fastddsser_sync
)

set_source_files_properties(
    yolov11/preprocess/yolov11_preprocess.cu
    yolov11/postprocess/yolov11_postprocess.cu
    PROPERTIES LANGUAGE CUDA
)

target_sources(vision_perception_activity PRIVATE
    yolov11/preprocess/yolov11_preprocess.cu
    yolov11/postprocess/yolov11_postprocess.cu
)

target_include_directories(vision_perception_activity PRIVATE
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data_sync
    /usr/src/jetson_multimedia_api/include
    /usr/local/cuda-11.4/targets/aarch64-linux/include
    /usr/include/opencv4
    ${PROJECT_SOURCE_DIR}/include
    ${PROJECT_SOURCE_DIR}/src/activity/vision_perception/yolov11/Postprocess
)

target_link_directories(vision_perception_activity PRIVATE
    /usr/lib/aarch64-linux-gnu/tegra
    /usr/lib/aarch64-linux-gnu/tegra-egl
    /usr/local/cuda-11.4/targets/aarch64-linux/lib
)

target_link_libraries(vision_perception_activity PRIVATE
    nvbufsurface
    nvonnxparser
    nvinfer
    nvinfer_plugin
    cudart
    cuda
    EGL
    opencv_core
    opencv_imgproc
    opencv_imgcodecs
    opencv_highgui
    opencv_videoio
)
