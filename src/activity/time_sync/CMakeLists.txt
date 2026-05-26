ns_add_activity(time_sync_activity
    SOURCES time_sync_activity.cpp
    LINK_LIBS thirdparty_fastdds thirdparty_yamlcpp fastddsser_sync
)

target_include_directories(time_sync_activity PRIVATE
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data_sync
)
