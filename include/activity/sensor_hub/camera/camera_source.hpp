#ifndef NEW_SYSTEM_ACTIVITY_SENSOR_HUB_CAMERA_CAMERA_SOURCE_HPP
#define NEW_SYSTEM_ACTIVITY_SENSOR_HUB_CAMERA_CAMERA_SOURCE_HPP

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "NvBufSurface.h"
#include "CSyncSensorFrameData.h"
#include "activity/common/local_buffer_registry.hpp"
#include "activity/sensor_hub/sensor_types.hpp"

typedef struct NvBufSurface NvBufSurface;

namespace newsys
{

class CameraSource
{
public:
    using FrameCallback = std::function<void(const CSyncCameraFrameData&)>;

    explicit CameraSource(const SensorHubCameraConfig& cfg);
    ~CameraSource();

    CameraSource(const CameraSource&) = delete;
    CameraSource& operator=(const CameraSource&) = delete;

    bool Start(const FrameCallback& callback);
    void Stop();

    bool GetLatestFrame(CSyncCameraFrameData* frame) const;
    const SensorHubCameraConfig& config() const { return cfg_; }

private:
    bool ConfigureVideoDevice() const;
    bool SetupJetsonDmabufBackend();
    bool AllocateJetsonBuffers();
    bool RequestJetsonBuffers();
    void ReleaseJetsonBuffers();
    void CaptureThreadFunc();
    void CaptureJetsonDmabufLoop();
    void StoreLatestFrame(const CSyncCameraFrameData& video_msg);
    uint64_t NowMs() const;
    std::string BuildV4l2ControlCommand() const;
    NvBufSurfaceColorFormat GetNvBufColorFormat() const;
    uint32_t GetV4L2PixelFormat() const;

    SensorHubCameraConfig cfg_;
    FrameCallback frame_callback_;
    std::atomic<bool> running_{false};
    std::thread capture_thread_;
    mutable std::mutex mutex_;
    CSyncCameraFrameData latest_video_;
    bool has_latest_video_{false};
    uint64_t latest_seq_{0};
    int video_fd_{-1};
    std::vector<int> jetson_dmabuf_fds_;
    std::vector<NvBufSurface*> jetson_nvbuf_surfaces_;
    LocalBufferRegistryServer buffer_registry_server_;
};

}  // namespace newsys

#endif
