ns_add_activity(radar_perception_activity
    SOURCES radar_perception_activity.cpp
    LINK_LIBS thirdparty_fastdds thirdparty_yamlcpp fastddsser_sync
)

target_include_directories(radar_perception_activity PRIVATE
    ${PROJECT_SOURCE_DIR}/submodules/fastddsser/data_sync
)
