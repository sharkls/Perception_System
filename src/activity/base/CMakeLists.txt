add_library(newsys_base SHARED
    activity_base.cpp
)

target_include_directories(newsys_base PUBLIC
    ${PROJECT_SOURCE_DIR}/include
)

target_link_libraries(newsys_base PUBLIC
    newsys_common
    newsys_fastdds_api
)
