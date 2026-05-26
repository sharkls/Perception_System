function(ns_register_thirdparty target_name lib_folder)
    add_library(${target_name} INTERFACE)
    target_include_directories(${target_name} INTERFACE
        ${NS_THIRDPARTY_ROOT}/${lib_folder}/include
    )
    target_link_directories(${target_name} INTERFACE
        ${NS_THIRDPARTY_ROOT}/${lib_folder}/lib/${NS_PLATFORM_LIB_DIR}
    )
endfunction()

ns_register_thirdparty(thirdparty_fastdds fastdds)
ns_register_thirdparty(thirdparty_fastcdr fastdds)
ns_register_thirdparty(thirdparty_protobuf protobuf)
ns_register_thirdparty(thirdparty_tinyxml2 tinyxml2)
ns_register_thirdparty(thirdparty_yamlcpp yaml-cpp)
ns_register_thirdparty(thirdparty_opencv opencv)
ns_register_thirdparty(thirdparty_tensorrt tensorrt)
ns_register_thirdparty(thirdparty_eigen eigen)
ns_register_thirdparty(thirdparty_pcl pcl)
ns_register_thirdparty(thirdparty_cuda cuda)
ns_register_thirdparty(thirdparty_example_lib example_lib)

target_link_libraries(thirdparty_fastdds INTERFACE
    fastrtps
)

target_link_libraries(thirdparty_fastcdr INTERFACE
    fastcdr
)

target_link_libraries(thirdparty_protobuf INTERFACE
    protobuf
    absl_log_internal_check_op
    absl_log_internal_message
    absl_base
    absl_strings
    absl_throw_delegate
    absl_raw_logging_internal
)

target_link_libraries(thirdparty_tinyxml2 INTERFACE
    tinyxml2
)
