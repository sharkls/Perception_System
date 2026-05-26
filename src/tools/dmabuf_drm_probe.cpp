#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <xf86drm.h>
#include <xf86drmMode.h>
#include <drm/drm_fourcc.h>

#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

namespace
{

struct ProbeOptions
{
    std::string video_device{"/dev/video1"};
    std::string drm_device{"/dev/dri/card0"};
    uint32_t width{3840};
    uint32_t height{2160};
    uint32_t pixelformat{V4L2_PIX_FMT_YUYV};
    uint32_t drm_fourcc{DRM_FORMAT_YUYV};
    uint32_t buffer_count{4};
    int timeout_ms{3000};
    bool set_format{false};
    bool set_controls{false};
    uint32_t bypass_mode{0};
    uint32_t sensor_mode{0};
    uint32_t trig_mode{0};
    std::string trig_pin;
};

int Xioctl(int fd, unsigned long request, void* arg)
{
    int ret = 0;
    do
    {
        ret = ioctl(fd, request, arg);
    } while (ret == -1 && errno == EINTR);
    return ret;
}

uint32_t ParsePixelFormat(const std::string& value)
{
    if (value == "YUYV") return V4L2_PIX_FMT_YUYV;
    if (value == "UYVY") return V4L2_PIX_FMT_UYVY;
    if (value == "NV12") return V4L2_PIX_FMT_NV12;
    if (value == "MJPG") return V4L2_PIX_FMT_MJPEG;
    return V4L2_PIX_FMT_YUYV;
}

uint32_t ParseDrmFourcc(const std::string& value)
{
    if (value == "YUYV") return DRM_FORMAT_YUYV;
    if (value == "UYVY") return DRM_FORMAT_UYVY;
    if (value == "NV12") return DRM_FORMAT_NV12;
    return DRM_FORMAT_YUYV;
}

void PrintUsage()
{
    std::cout
        << "usage: dmabuf_drm_probe [--video-device /dev/video1] [--drm-device /dev/dri/card0]\n"
        << "                       [--set-controls --bypass-mode 0 --sensor-mode 4 --trig-mode 0 --trig-pin 0xffff0008]\n"
        << "                       [--set-format --width 3840 --height 2160 --pixfmt YUYV --drm-fourcc YUYV]\n";
}

bool ParseArgs(int argc, char** argv, ProbeOptions* options)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--video-device" && i + 1 < argc)
        {
            options->video_device = argv[++i];
        }
        else if (arg == "--drm-device" && i + 1 < argc)
        {
            options->drm_device = argv[++i];
        }
        else if (arg == "--width" && i + 1 < argc)
        {
            options->width = static_cast<uint32_t>(std::stoul(argv[++i]));
        }
        else if (arg == "--height" && i + 1 < argc)
        {
            options->height = static_cast<uint32_t>(std::stoul(argv[++i]));
        }
        else if (arg == "--pixfmt" && i + 1 < argc)
        {
            options->pixelformat = ParsePixelFormat(argv[++i]);
        }
        else if (arg == "--drm-fourcc" && i + 1 < argc)
        {
            options->drm_fourcc = ParseDrmFourcc(argv[++i]);
        }
        else if (arg == "--buffers" && i + 1 < argc)
        {
            options->buffer_count = static_cast<uint32_t>(std::stoul(argv[++i]));
        }
        else if (arg == "--timeout-ms" && i + 1 < argc)
        {
            options->timeout_ms = std::stoi(argv[++i]);
        }
        else if (arg == "--set-format")
        {
            options->set_format = true;
        }
        else if (arg == "--set-controls")
        {
            options->set_controls = true;
        }
        else if (arg == "--bypass-mode" && i + 1 < argc)
        {
            options->bypass_mode = static_cast<uint32_t>(std::stoul(argv[++i]));
        }
        else if (arg == "--sensor-mode" && i + 1 < argc)
        {
            options->sensor_mode = static_cast<uint32_t>(std::stoul(argv[++i]));
        }
        else if (arg == "--trig-mode" && i + 1 < argc)
        {
            options->trig_mode = static_cast<uint32_t>(std::stoul(argv[++i]));
        }
        else if (arg == "--trig-pin" && i + 1 < argc)
        {
            options->trig_pin = argv[++i];
        }
        else
        {
            PrintUsage();
            return false;
        }
    }
    return true;
}

bool SetControlsIfNeeded(const ProbeOptions& options)
{
    if (!options.set_controls)
    {
        return true;
    }
    std::string control_cmd = "bypass_mode=" + std::to_string(options.bypass_mode) +
                              ",sensor_mode=" + std::to_string(options.sensor_mode);
    if (!options.trig_pin.empty())
    {
        control_cmd += ",trig_mode=" + std::to_string(options.trig_mode) +
                       ",trig_pin=" + options.trig_pin;
    }
    std::string cmd = "v4l2-ctl -d " + options.video_device + " --set-ctrl " + control_cmd;
    return std::system(cmd.c_str()) == 0;
}

bool SetFormatIfNeeded(int fd, const ProbeOptions& options, v4l2_format* fmt)
{
    memset(fmt, 0, sizeof(*fmt));
    fmt->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (options.set_format)
    {
        fmt->fmt.pix.width = options.width;
        fmt->fmt.pix.height = options.height;
        fmt->fmt.pix.pixelformat = options.pixelformat;
        fmt->fmt.pix.field = V4L2_FIELD_NONE;
        if (Xioctl(fd, VIDIOC_S_FMT, fmt) < 0)
        {
            perror("VIDIOC_S_FMT");
            return false;
        }
    }
    else
    {
        if (Xioctl(fd, VIDIOC_G_FMT, fmt) < 0)
        {
            perror("VIDIOC_G_FMT");
            return false;
        }
    }
    std::cout << "[probe] format width=" << fmt->fmt.pix.width
              << " height=" << fmt->fmt.pix.height
              << " bytesperline=" << fmt->fmt.pix.bytesperline
              << " sizeimage=" << fmt->fmt.pix.sizeimage << "\n";
    return true;
}

bool RequestBuffers(int fd, uint32_t count)
{
    v4l2_requestbuffers req{};
    req.count = count;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (Xioctl(fd, VIDIOC_REQBUFS, &req) < 0)
    {
        perror("VIDIOC_REQBUFS");
        return false;
    }
    return req.count > 0;
}

bool ExportDmaBufs(int fd, uint32_t count, std::vector<int>* fds)
{
    for (uint32_t i = 0; i < count; ++i)
    {
        v4l2_exportbuffer expbuf{};
        expbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        expbuf.index = i;
        expbuf.flags = O_CLOEXEC;
        if (Xioctl(fd, VIDIOC_EXPBUF, &expbuf) < 0)
        {
            perror("VIDIOC_EXPBUF");
            return false;
        }
        fds->push_back(expbuf.fd);
        std::cout << "[probe] exported dma-buf index=" << i << " fd=" << expbuf.fd << "\n";
    }
    return true;
}

bool QueueAllBuffers(int fd, uint32_t count)
{
    for (uint32_t i = 0; i < count; ++i)
    {
        v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        if (Xioctl(fd, VIDIOC_QBUF, &buf) < 0)
        {
            perror("VIDIOC_QBUF");
            return false;
        }
    }
    return true;
}

bool CaptureOneFrame(int fd, int timeout_ms, v4l2_buffer* out_buf)
{
    v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (Xioctl(fd, VIDIOC_STREAMON, &type) < 0)
    {
        perror("VIDIOC_STREAMON");
        return false;
    }

    pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;
    const int poll_ret = poll(&pfd, 1, timeout_ms);
    if (poll_ret <= 0)
    {
        std::cerr << "[probe] poll timeout or error ret=" << poll_ret << "\n";
        Xioctl(fd, VIDIOC_STREAMOFF, &type);
        return false;
    }

    memset(out_buf, 0, sizeof(*out_buf));
    out_buf->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    out_buf->memory = V4L2_MEMORY_MMAP;
    if (Xioctl(fd, VIDIOC_DQBUF, out_buf) < 0)
    {
        perror("VIDIOC_DQBUF");
        Xioctl(fd, VIDIOC_STREAMOFF, &type);
        return false;
    }

    std::cout << "[probe] captured frame index=" << out_buf->index
              << " bytesused=" << out_buf->bytesused
              << " sequence=" << out_buf->sequence << "\n";
    return true;
}

bool PickConnectorAndCrtc(int drm_fd, uint32_t* connector_id, uint32_t* crtc_id, drmModeModeInfo* mode)
{
    drmModeRes* res = drmModeGetResources(drm_fd);
    if (res == nullptr)
    {
        std::cerr << "[probe] drmModeGetResources failed\n";
        return false;
    }

    bool ok = false;
    for (int i = 0; i < res->count_connectors && !ok; ++i)
    {
        drmModeConnector* conn = drmModeGetConnector(drm_fd, res->connectors[i]);
        if (conn == nullptr)
        {
            continue;
        }
        if (conn->connection == DRM_MODE_CONNECTED && conn->count_modes > 0)
        {
            *connector_id = conn->connector_id;
            *mode = conn->modes[0];
            if (res->count_crtcs > 0)
            {
                *crtc_id = res->crtcs[0];
                ok = true;
            }
        }
        drmModeFreeConnector(conn);
    }

    drmModeFreeResources(res);
    return ok;
}

bool ImportAndDisplay(int drm_fd,
                      int dma_fd,
                      const v4l2_format& fmt,
                      uint32_t drm_fourcc,
                      uint32_t* out_fb_id)
{
    uint32_t handle = 0;
    if (drmPrimeFDToHandle(drm_fd, dma_fd, &handle) != 0)
    {
        std::cerr << "[probe] drmPrimeFDToHandle failed errno=" << errno
                  << " (" << strerror(errno) << ")\n";
        return false;
    }

    uint32_t handles[4] = {};
    uint32_t pitches[4] = {};
    uint32_t offsets[4] = {};
    handles[0] = handle;
    pitches[0] = fmt.fmt.pix.bytesperline;
    offsets[0] = 0;

    if (drmModeAddFB2(drm_fd,
                      fmt.fmt.pix.width,
                      fmt.fmt.pix.height,
                      drm_fourcc,
                      handles,
                      pitches,
                      offsets,
                      out_fb_id,
                      0) != 0)
    {
        std::cerr << "[probe] drmModeAddFB2 failed errno=" << errno
                  << " (" << strerror(errno) << ")\n";
        return false;
    }
    return true;
}

} // namespace

int main(int argc, char** argv)
{
    ProbeOptions options;
    if (!ParseArgs(argc, argv, &options))
    {
        return 1;
    }

    const int video_fd = open(options.video_device.c_str(), O_RDWR | O_NONBLOCK);
    if (video_fd < 0)
    {
        perror("open(video)");
        return 2;
    }

    const int drm_fd = open(options.drm_device.c_str(), O_RDWR | O_CLOEXEC);
    if (drm_fd < 0)
    {
        perror("open(drm)");
        close(video_fd);
        return 3;
    }

    v4l2_format fmt{};
    std::vector<int> dma_fds;
    v4l2_buffer captured{};

    bool ok = SetControlsIfNeeded(options) &&
              SetFormatIfNeeded(video_fd, options, &fmt) &&
              RequestBuffers(video_fd, options.buffer_count) &&
              ExportDmaBufs(video_fd, options.buffer_count, &dma_fds) &&
              QueueAllBuffers(video_fd, options.buffer_count) &&
              CaptureOneFrame(video_fd, options.timeout_ms, &captured);

    if (!ok)
    {
        for (int fd : dma_fds) close(fd);
        close(drm_fd);
        close(video_fd);
        std::cerr << "[probe] DMA-BUF -> DRM probe: FAILED before DRM import stage\n";
        return 4;
    }

    uint32_t connector_id = 0;
    uint32_t crtc_id = 0;
    drmModeModeInfo mode{};
    if (!PickConnectorAndCrtc(drm_fd, &connector_id, &crtc_id, &mode))
    {
        for (int fd : dma_fds) close(fd);
        close(drm_fd);
        close(video_fd);
        std::cerr << "[probe] no active DRM connector/crtc found\n";
        return 5;
    }

    uint32_t fb_id = 0;
    if (!ImportAndDisplay(drm_fd, dma_fds[captured.index], fmt, options.drm_fourcc, &fb_id))
    {
        for (int fd : dma_fds) close(fd);
        close(drm_fd);
        close(video_fd);
        std::cerr << "[probe] DMA-BUF -> DRM probe: FAILED at framebuffer import stage\n";
        return 6;
    }

    if (drmModeSetCrtc(drm_fd, crtc_id, fb_id, 0, 0, &connector_id, 1, &mode) != 0)
    {
        std::cerr << "[probe] drmModeSetCrtc failed errno=" << errno
                  << " (" << strerror(errno) << ")\n";
        drmModeRmFB(drm_fd, fb_id);
        for (int fd : dma_fds) close(fd);
        close(drm_fd);
        close(video_fd);
        std::cerr << "[probe] DMA-BUF -> DRM probe: FAILED at display stage\n";
        return 7;
    }

    std::cout << "[probe] DMA-BUF -> DRM display: PASSED\n";
    std::cout << "[probe] displaying one frame for 3 seconds...\n";
    sleep(3);

    drmModeRmFB(drm_fd, fb_id);
    for (int fd : dma_fds) close(fd);
    close(drm_fd);
    close(video_fd);
    return 0;
}
