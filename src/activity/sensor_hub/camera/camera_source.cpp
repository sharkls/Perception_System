#include "activity/sensor_hub/camera/camera_source.hpp"

#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <iostream>
#include <poll.h>
#include <sstream>
#include <sys/ioctl.h>
#include <unistd.h>

#include <linux/videodev2.h>

namespace newsys
{

namespace
{

constexpr uint8_t kStorageModeExternalHandle = 1;

constexpr uint8_t kPixelFormatUnknown = 0;
constexpr uint8_t kPixelFormatUYVY = 1;
constexpr uint8_t kPixelFormatYUYV = 2;
constexpr uint8_t kPixelFormatNV16 = 3;
constexpr uint8_t kPixelFormatNV12 = 4;
constexpr uint8_t kPixelFormatRGB = 5;
constexpr uint8_t kPixelFormatBGR = 6;

constexpr uint8_t kMemoryTypeJetsonDmabuf = 1;
constexpr uint8_t kCameraDataType = 1;
constexpr uint8_t kCameraSourceType = 1;

int Xioctl(int fd, unsigned long request, void* arg)
{
    int ret = 0;
    do
    {
        ret = ioctl(fd, request, arg);
    } while (ret == -1 && errno == EINTR);
    return ret;
}

uint64_t TimevalToMs(const timeval& tv)
{
    return static_cast<uint64_t>(tv.tv_sec) * 1000ULL +
        static_cast<uint64_t>(tv.tv_usec) / 1000ULL;
}

uint32_t ParseV4L2PixelFormat(const std::string& value)
{
    if (value == "UYVY") return V4L2_PIX_FMT_UYVY;
    if (value == "YUYV") return V4L2_PIX_FMT_YUYV;
    if (value == "NV16") return V4L2_PIX_FMT_NV16;
    if (value == "NV12") return V4L2_PIX_FMT_NV12;
    return V4L2_PIX_FMT_UYVY;
}

uint8_t ToMessagePixelFormat(const std::string& value)
{
    if (value == "UYVY") return kPixelFormatUYVY;
    if (value == "YUYV") return kPixelFormatYUYV;
    if (value == "NV16") return kPixelFormatNV16;
    if (value == "NV12") return kPixelFormatNV12;
    if (value == "RGB") return kPixelFormatRGB;
    if (value == "BGR") return kPixelFormatBGR;
    return kPixelFormatUnknown;
}

}  // namespace

CameraSource::CameraSource(const SensorHubCameraConfig& cfg)
    : cfg_(cfg)
{
}

CameraSource::~CameraSource()
{
    Stop();
}

bool CameraSource::Start(const FrameCallback& callback)
{
    frame_callback_ = callback;
    running_.store(true);

    const bool ok = SetupJetsonDmabufBackend();
    if (!ok)
    {
        running_.store(false);
        Stop();
        return false;
    }

    capture_thread_ = std::thread(&CameraSource::CaptureThreadFunc, this);
    return true;
}

void CameraSource::Stop()
{
    running_.store(false);

    if (capture_thread_.joinable())
    {
        capture_thread_.join();
    }

    if (video_fd_ >= 0)
    {
        enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ioctl(video_fd_, VIDIOC_STREAMOFF, &type);
        close(video_fd_);
        video_fd_ = -1;
    }

    ReleaseJetsonBuffers();
}

bool CameraSource::GetLatestFrame(CSyncCameraFrameData* frame) const
{
    if (frame == nullptr)
    {
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_latest_video_)
    {
        return false;
    }

    *frame = latest_video_;
    return true;
}

bool CameraSource::ConfigureVideoDevice() const
{
    if (!cfg_.enable_v4l2_config)
    {
        return true;
    }

    const std::string cmd = BuildV4l2ControlCommand();
    const int ret = std::system(cmd.c_str());
    if (ret != 0)
    {
        std::cerr << "[sensor_hub][camera] v4l2 configure failed, cmd=" << cmd << "\n";
        return false;
    }
    return true;
}

bool CameraSource::SetupJetsonDmabufBackend()
{
    if (!ConfigureVideoDevice())
    {
        return false;
    }
    if (!AllocateJetsonBuffers())
    {
        return false;
    }
    if (!RequestJetsonBuffers())
    {
        return false;
    }
    if (cfg_.enable_registry && !buffer_registry_server_.Start(cfg_.registry_socket_path))
    {
        std::cerr << "[sensor_hub][camera] failed to start local buffer registry server\n";
        return false;
    }
    return true;
}

bool CameraSource::AllocateJetsonBuffers()
{
    NvBufSurf::NvCommonAllocateParams params{};
    params.memType = NVBUF_MEM_SURFACE_ARRAY;
    params.width = cfg_.width;
    params.height = cfg_.height;
    params.layout = NVBUF_LAYOUT_PITCH;
    params.colorFormat = GetNvBufColorFormat();
    params.memtag = NvBufSurfaceTag_CAMERA;
    if (params.colorFormat == NVBUF_COLOR_FORMAT_INVALID)
    {
        std::cerr << "[sensor_hub][camera] unsupported pixel_format for jetson_dmabuf: " << cfg_.pixel_format << "\n";
        return false;
    }

    jetson_dmabuf_fds_.assign(cfg_.buffer_count, -1);
    if (NvBufSurf::NvAllocate(&params, cfg_.buffer_count, jetson_dmabuf_fds_.data()) != 0)
    {
        std::cerr << "[sensor_hub][camera] NvBufSurf::NvAllocate failed\n";
        return false;
    }

    jetson_nvbuf_surfaces_.resize(cfg_.buffer_count, nullptr);
    for (uint32_t i = 0; i < cfg_.buffer_count; ++i)
    {
        if (NvBufSurfaceFromFd(jetson_dmabuf_fds_[i], reinterpret_cast<void**>(&jetson_nvbuf_surfaces_[i])) != 0)
        {
            std::cerr << "[sensor_hub][camera] NvBufSurfaceFromFd failed for fd=" << jetson_dmabuf_fds_[i] << "\n";
            return false;
        }
        if (NvBufSurfaceMap(jetson_nvbuf_surfaces_[i], 0, 0, NVBUF_MAP_READ_WRITE) != 0)
        {
            std::cerr << "[sensor_hub][camera] NvBufSurfaceMap failed for fd=" << jetson_dmabuf_fds_[i] << "\n";
            return false;
        }
    }
    return true;
}

bool CameraSource::RequestJetsonBuffers()
{
    video_fd_ = open(cfg_.device.c_str(), O_RDWR | O_NONBLOCK);
    if (video_fd_ < 0)
    {
        perror("open(video)");
        return false;
    }

    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = cfg_.width;
    fmt.fmt.pix.height = cfg_.height;
    fmt.fmt.pix.pixelformat = GetV4L2PixelFormat();
    fmt.fmt.pix.field = V4L2_FIELD_NONE;
    if (Xioctl(video_fd_, VIDIOC_S_FMT, &fmt) < 0)
    {
        perror("VIDIOC_S_FMT");
        return false;
    }

    v4l2_requestbuffers req{};
    req.count = cfg_.buffer_count;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_DMABUF;
    if (Xioctl(video_fd_, VIDIOC_REQBUFS, &req) < 0)
    {
        perror("VIDIOC_REQBUFS");
        return false;
    }

    for (uint32_t i = 0; i < cfg_.buffer_count; ++i)
    {
        v4l2_buffer buf{};
        buf.index = i;
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_DMABUF;
        if (Xioctl(video_fd_, VIDIOC_QUERYBUF, &buf) < 0)
        {
            perror("VIDIOC_QUERYBUF");
            return false;
        }
        buf.m.fd = jetson_dmabuf_fds_[i];
        if (Xioctl(video_fd_, VIDIOC_QBUF, &buf) < 0)
        {
            perror("VIDIOC_QBUF");
            return false;
        }
    }

    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (Xioctl(video_fd_, VIDIOC_STREAMON, &type) < 0)
    {
        perror("VIDIOC_STREAMON");
        return false;
    }
    return true;
}

void CameraSource::ReleaseJetsonBuffers()
{
    buffer_registry_server_.Stop();
    for (auto* surf : jetson_nvbuf_surfaces_)
    {
        if (surf != nullptr)
        {
            NvBufSurfaceUnMap(surf, 0, 0);
        }
    }
    jetson_nvbuf_surfaces_.clear();

    for (int fd : jetson_dmabuf_fds_)
    {
        if (fd > 0)
        {
            NvBufSurf::NvDestroy(fd);
        }
    }
    jetson_dmabuf_fds_.clear();
}

void CameraSource::CaptureThreadFunc()
{
    CaptureJetsonDmabufLoop();
}

void CameraSource::CaptureJetsonDmabufLoop()
{
    uint32_t frame_id = 0;
    while (running_.load())
    {
        v4l2_buffer v4l2_buf{};
        v4l2_buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        v4l2_buf.memory = V4L2_MEMORY_DMABUF;

        pollfd pfd{};
        pfd.fd = video_fd_;
        pfd.events = POLLIN;
        if (poll(&pfd, 1, static_cast<int>(cfg_.sample_timeout_ms)) <= 0)
        {
            continue;
        }

        if (Xioctl(video_fd_, VIDIOC_DQBUF, &v4l2_buf) < 0)
        {
            perror("VIDIOC_DQBUF");
            continue;
        }

        NvBufSurface* surf = jetson_nvbuf_surfaces_[v4l2_buf.index];
        if (surf == nullptr)
        {
            std::cerr << "[sensor_hub][camera] null NvBufSurface for index=" << v4l2_buf.index << "\n";
            Xioctl(video_fd_, VIDIOC_QBUF, &v4l2_buf);
            continue;
        }

        if (NvBufSurfaceSyncForCpu(surf, 0, 0) != 0)
        {
            std::cerr << "[sensor_hub][camera] NvBufSurfaceSyncForCpu failed\n";
            Xioctl(video_fd_, VIDIOC_QBUF, &v4l2_buf);
            continue;
        }

        const uint32_t size = v4l2_buf.bytesused > 0 ? v4l2_buf.bytesused : surf->surfaceList[0].dataSize;

        const uint64_t capture_ts_ms = (v4l2_buf.timestamp.tv_sec != 0 || v4l2_buf.timestamp.tv_usec != 0)
            ? TimevalToMs(v4l2_buf.timestamp)
            : NowMs();

        CSyncCameraFrameData video_msg;
        video_msg.base_info().eDataType(kCameraDataType);
        video_msg.base_info().eDataSourceType(kCameraSourceType);
        video_msg.base_info().unFrameId(frame_id++);
        video_msg.base_info().lTimeStamp(capture_ts_ms);
        video_msg.base_info().mapTimeStamp()[kCameraDataType] = video_msg.base_info().lTimeStamp();
        video_msg.ucCameraId(static_cast<uint8_t>(cfg_.camera_id));
        video_msg.strCameraName("camera" + std::to_string(cfg_.camera_id));
        video_msg.strCameraFrameId("camera_" + std::to_string(cfg_.camera_id));
        video_msg.usImageWidth(static_cast<uint16_t>(cfg_.width));
        video_msg.usImageHeight(static_cast<uint16_t>(cfg_.height));
        video_msg.ePixelFormat(ToMessagePixelFormat(cfg_.pixel_format));
        video_msg.ucReserved0(0);
        video_msg.usReserved1(0);
        video_msg.buffer().eStorageMode(kStorageModeExternalHandle);
        video_msg.buffer().eMemoryType(kMemoryTypeJetsonDmabuf);
        video_msg.buffer().ucPlaneCount(1);
        video_msg.buffer().ucReserved(0);
        video_msg.buffer().unDataBytes(size);
        video_msg.buffer().vecPlaneStride(std::vector<uint32_t>{static_cast<uint32_t>(surf->surfaceList[0].pitch)});
        video_msg.buffer().vecPlaneOffset(std::vector<uint32_t>{0});
        video_msg.buffer().vecPlaneBytesUsed(std::vector<uint32_t>{size});
        video_msg.buffer().lBufferHandle(static_cast<int64_t>(jetson_dmabuf_fds_[v4l2_buf.index]));
        video_msg.buffer().strBufferToken(cfg_.token_prefix + "_buffer" + std::to_string(v4l2_buf.index));
        video_msg.buffer().strRegistrySocketPath(cfg_.registry_socket_path);
        video_msg.vecImageBuf().clear();

        if (cfg_.enable_registry)
        {
            buffer_registry_server_.RegisterToken(video_msg.buffer().strBufferToken(), jetson_dmabuf_fds_[v4l2_buf.index]);
        }

        StoreLatestFrame(video_msg);
        std::cout << "[sensor_hub][camera] capture camera=" << static_cast<int>(video_msg.ucCameraId())
                  << " frame=" << video_msg.base_info().unFrameId()
                  << " bytes=" << video_msg.buffer().unDataBytes()
                  << " fd=" << video_msg.buffer().lBufferHandle()
                  << " mode=jetson_dmabuf\n";

        if (Xioctl(video_fd_, VIDIOC_QBUF, &v4l2_buf) < 0)
        {
            perror("VIDIOC_QBUF");
        }
    }
}

void CameraSource::StoreLatestFrame(const CSyncCameraFrameData& video_msg)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_video_ = video_msg;
        has_latest_video_ = true;
        ++latest_seq_;
    }

    if (frame_callback_)
    {
        frame_callback_(video_msg);
    }
}

uint64_t CameraSource::NowMs() const
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
}

std::string CameraSource::BuildV4l2ControlCommand() const
{
    std::ostringstream cmd;
    cmd << "v4l2-ctl -d " << cfg_.device
        << " --set-fmt-video=width=" << cfg_.width
        << ",height=" << cfg_.height;

    cmd << " --set-ctrl bypass_mode=" << cfg_.bypass_mode
        << ",sensor_mode=" << cfg_.sensor_mode;

    if (cfg_.enable_trigger_config)
    {
        cmd << ",trig_mode=" << cfg_.trig_mode
            << ",trig_pin=" << cfg_.trig_pin;
    }
    return cmd.str();
}

NvBufSurfaceColorFormat CameraSource::GetNvBufColorFormat() const
{
    if (cfg_.pixel_format == "UYVY") return NVBUF_COLOR_FORMAT_UYVY;
    if (cfg_.pixel_format == "YUYV") return NVBUF_COLOR_FORMAT_YUYV;
    if (cfg_.pixel_format == "NV16") return NVBUF_COLOR_FORMAT_NV16;
    if (cfg_.pixel_format == "NV12") return NVBUF_COLOR_FORMAT_NV12;
    return NVBUF_COLOR_FORMAT_INVALID;
}

uint32_t CameraSource::GetV4L2PixelFormat() const
{
    return ParseV4L2PixelFormat(cfg_.pixel_format);
}

}  // namespace newsys
