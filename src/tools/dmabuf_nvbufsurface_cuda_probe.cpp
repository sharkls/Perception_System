#include <EGL/egl.h>
#include <cuda.h>
#include <cudaEGL.h>
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include <nvbufsurface.h>

namespace
{

struct ProbeOptions
{
    std::string device{"/dev/video1"};
    uint32_t width{3840};
    uint32_t height{2160};
    uint32_t pixelformat{V4L2_PIX_FMT_UYVY};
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
    if (value == "NV16") return V4L2_PIX_FMT_NV16;
    return V4L2_PIX_FMT_UYVY;
}

void PrintUsage()
{
    std::cout
        << "usage: dmabuf_nvbufsurface_cuda_probe --device /dev/video1\n"
        << "       [--set-controls --bypass-mode 0 --sensor-mode 4 --trig-mode 0 --trig-pin 0xffff0008]\n"
        << "       [--set-format --width 3840 --height 2160 --pixfmt UYVY|YUYV|NV16]\n";
}

bool ParseArgs(int argc, char** argv, ProbeOptions* options)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        if (arg == "--device" && i + 1 < argc)
        {
            options->device = argv[++i];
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
    std::string cmd = "v4l2-ctl -d " + options.device + " --set-ctrl " + control_cmd;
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

bool ProbeNvBufSurfaceAndCuda(int dma_fd)
{
    void* raw_surface = nullptr;
    if (NvBufSurfaceFromFd(dma_fd, &raw_surface) != 0)
    {
        std::cerr << "[probe] NvBufSurfaceFromFd failed\n";
        return false;
    }

    auto* surface = reinterpret_cast<NvBufSurface*>(raw_surface);
    if (surface == nullptr)
    {
        std::cerr << "[probe] NvBufSurfaceFromFd returned null surface\n";
        return false;
    }

    if (NvBufSurfaceMapEglImage(surface, 0) != 0)
    {
        std::cerr << "[probe] NvBufSurfaceMapEglImage failed\n";
        return false;
    }

    if (surface->surfaceList[0].mappedAddr.eglImage == nullptr)
    {
        std::cerr << "[probe] eglImage is null after NvBufSurfaceMapEglImage\n";
        return false;
    }

    CUresult cu_ret = cuInit(0);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuInit failed: " << static_cast<int>(cu_ret) << "\n";
        return false;
    }

    CUdevice cu_device = 0;
    cu_ret = cuDeviceGet(&cu_device, 0);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuDeviceGet failed: " << static_cast<int>(cu_ret) << "\n";
        return false;
    }

    CUcontext cu_context = nullptr;
    cu_ret = cuCtxCreate(&cu_context, 0, cu_device);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuCtxCreate failed: " << static_cast<int>(cu_ret) << "\n";
        return false;
    }

    CUgraphicsResource resource = nullptr;
    cu_ret = cuGraphicsEGLRegisterImage(
        &resource,
        static_cast<EGLImageKHR>(surface->surfaceList[0].mappedAddr.eglImage),
        CU_GRAPHICS_MAP_RESOURCE_FLAGS_NONE);

    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuGraphicsEGLRegisterImage failed: " << static_cast<int>(cu_ret) << "\n";
        cuCtxDestroy(cu_context);
        return false;
    }

    cuGraphicsUnregisterResource(resource);
    cuCtxDestroy(cu_context);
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

    const int fd = open(options.device.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0)
    {
        perror("open");
        return 2;
    }

    v4l2_format fmt{};
    std::vector<int> dma_fds;
    v4l2_buffer captured{};

    bool ok = SetControlsIfNeeded(options) &&
              SetFormatIfNeeded(fd, options, &fmt) &&
              RequestBuffers(fd, options.buffer_count) &&
              ExportDmaBufs(fd, options.buffer_count, &dma_fds) &&
              QueueAllBuffers(fd, options.buffer_count) &&
              CaptureOneFrame(fd, options.timeout_ms, &captured);

    if (!ok)
    {
        for (int dma_fd : dma_fds) close(dma_fd);
        close(fd);
        std::cerr << "[probe] DMA-BUF -> NvBufSurface/CUDA probe: FAILED before NvBufSurface stage\n";
        return 3;
    }

    ok = ProbeNvBufSurfaceAndCuda(dma_fds[captured.index]);

    for (int dma_fd : dma_fds) close(dma_fd);
    close(fd);

    if (!ok)
    {
        std::cerr << "[probe] DMA-BUF -> NvBufSurface -> CUDA probe: FAILED\n";
        return 4;
    }

    std::cout << "[probe] DMA-BUF -> NvBufSurface -> EGLImage -> CUDA register: PASSED\n";
    return 0;
}
