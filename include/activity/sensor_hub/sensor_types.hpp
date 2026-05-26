#ifndef NEW_SYSTEM_ACTIVITY_SENSOR_HUB_SENSOR_TYPES_HPP
#define NEW_SYSTEM_ACTIVITY_SENSOR_HUB_SENSOR_TYPES_HPP

#include <cstdint>
#include <string>

namespace newsys
{

struct SensorHubCameraConfig
{
    std::string pixel_format{"UYVY"};
    bool enable_v4l2_config{true};
    bool enable_trigger_config{true};
    std::string camera_type{"sgx-yuv-gmsl2"};
    std::string camera_name{"SG8A_ORIN_GMSL2"};
    std::string device{"/dev/video0"};
    std::string publish_topic{"/sensor_hub/camera0/raw"};
    uint32_t sample_timeout_ms{100};
    bool enable_registry{true};
    std::string registry_socket_path{"/tmp/new_system_buffer_registry.sock"};
    std::string token_prefix{"camera0"};
    uint32_t camera_id{0};
    uint32_t width{1920};
    uint32_t height{1080};
    uint32_t buffer_count{4};
    uint32_t sensor_mode{4};
    uint32_t trig_mode{0};
    std::string trig_pin{"0xffff0008"};
    uint32_t bypass_mode{0};
    uint32_t io_mode{2};
};

struct SensorHubLidarConfig
{
    bool enabled{false};
    std::string publish_topic{"/sensor_hub/lidar/batch"};
    std::string lidar_type{"RSAIRY"};
    std::string host_address{"0.0.0.0"};
    std::string sensor_address;
    uint16_t msop_port{6699};
    uint16_t difop_port{7788};
    uint16_t imu_port{0};
    uint32_t socket_recv_buf{4 * 1024 * 1024};
    bool use_lidar_clock{false};
    bool dense_points{false};
    bool ts_first_point{false};
    bool wait_for_difop{true};
    float min_distance{0.2F};
    float max_distance{200.0F};
    float start_angle{0.0F};
    float end_angle{360.0F};
    float split_angle{0.0F};
    std::string frame_id{"rslidar"};
    bool enable_registry{true};
    std::string registry_socket_path{"/tmp/new_system_buffer_registry_lidar.sock"};
    std::string token_prefix{"lidar"};
    uint32_t shared_buffer_count{4};
};

}  // namespace newsys

#endif
