#ifndef NEW_SYSTEM_ACTIVITY_SENSOR_HUB_IMU_IMU_SOURCE_HPP
#define NEW_SYSTEM_ACTIVITY_SENSOR_HUB_IMU_IMU_SOURCE_HPP

#include <atomic>
#include <functional>
#include <string>

#include "CSyncSensorFrameData.h"

namespace newsys
{

class ImuSource
{
public:
    using ImuFrameCallback = std::function<void(const CSyncImuFrameData&)>;

    explicit ImuSource(std::string source_name);
    ~ImuSource() = default;

    ImuSource(const ImuSource&) = delete;
    ImuSource& operator=(const ImuSource&) = delete;

    virtual bool Start(const ImuFrameCallback& callback) = 0;
    virtual void Stop() = 0;

    const std::string& source_name() const { return source_name_; }
    bool running() const { return running_.load(); }

protected:
    std::string source_name_;
    ImuFrameCallback frame_callback_;
    std::atomic<bool> running_{false};
};

}  // namespace newsys

#endif
