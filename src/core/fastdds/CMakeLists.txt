add_library(newsys_fastdds_api SHARED
    dds_node.cpp
    dds_writer.cpp
)

target_include_directories(newsys_fastdds_api PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(newsys_fastdds_api PUBLIC
    newsys_common
    thirdparty_fastdds
    thirdparty_fastcdr
)
