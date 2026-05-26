#include <EGL/egl.h>
#include <EGL/eglext.h>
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

#include "NvBufSurface.h"
#include "nvbufsurface.h"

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
    uint32_t sensor_mode{4};
    uint32_t trig_mode{0};
    std::string trig_pin{"0xffff0008"};
};

struct BufferRecord
{
    int dmabuf_fd{-1};
    unsigned char* mapped_ptr{nullptr};
    uint32_t size{0};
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
    if (value == "UYVY") return V4L2_PIX_FMT_UYVY;
    if (value == "YUYV") return V4L2_PIX_FMT_YUYV;
    if (value == "VYUY") return V4L2_PIX_FMT_VYUY;
    if (value == "YVYU") return V4L2_PIX_FMT_YVYU;
    if (value == "NV16") return V4L2_PIX_FMT_NV16;
    return V4L2_PIX_FMT_UYVY;
}

NvBufSurfaceColorFormat ToNvColor(uint32_t pixfmt)
{
    switch (pixfmt)
    {
    case V4L2_PIX_FMT_UYVY: return NVBUF_COLOR_FORMAT_UYVY;
    case V4L2_PIX_FMT_YUYV: return NVBUF_COLOR_FORMAT_YUYV;
    case V4L2_PIX_FMT_VYUY: return NVBUF_COLOR_FORMAT_VYUY;
    case V4L2_PIX_FMT_YVYU: return NVBUF_COLOR_FORMAT_YVYU;
    case V4L2_PIX_FMT_NV16: return NVBUF_COLOR_FORMAT_NV16;
    default: return NVBUF_COLOR_FORMAT_INVALID;
    }
}

void PrintUsage()
{
    std::cout
        << "usage: v4l2_dmabuf_nvmm_probe --device /dev/video1\n"
        << "       [--set-controls --bypass-mode 0 --sensor-mode 4 --trig-mode 0 --trig-pin 0xffff0008]\n"
        << "       [--set-format --width 3840 --height 2160 --pixfmt UYVY|YUYV|NV16]\n";
}

bool ParseArgs(int argc, char** argv, ProbeOptions* options)
{
    for (int i = 1; i < argc; ++i)
    {
        std::string arg = argv[i];
        if (arg == "--device" && i + 1 < argc) options->device = argv[++i];
        else if (arg == "--width" && i + 1 < argc) options->width = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (arg == "--height" && i + 1 < argc) options->height = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (arg == "--pixfmt" && i + 1 < argc) options->pixelformat = ParsePixelFormat(argv[++i]);
        else if (arg == "--buffers" && i + 1 < argc) options->buffer_count = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (arg == "--timeout-ms" && i + 1 < argc) options->timeout_ms = std::stoi(argv[++i]);
        else if (arg == "--set-format") options->set_format = true;
        else if (arg == "--set-controls") options->set_controls = true;
        else if (arg == "--bypass-mode" && i + 1 < argc) options->bypass_mode = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (arg == "--sensor-mode" && i + 1 < argc) options->sensor_mode = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (arg == "--trig-mode" && i + 1 < argc) options->trig_mode = static_cast<uint32_t>(std::stoul(argv[++i]));
        else if (arg == "--trig-pin" && i + 1 < argc) options->trig_pin = argv[++i];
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
    const int ret = std::system(cmd.c_str());
    if (ret != 0)
    {
        std::cerr << "[probe] failed to set controls: " << cmd << "\n";
        return false;
    }
    return true;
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
    else if (Xioctl(fd, VIDIOC_G_FMT, fmt) < 0)
    {
        perror("VIDIOC_G_FMT");
        return false;
    }

    std::cout << "[probe] format width=" << fmt->fmt.pix.width
              << " height=" << fmt->fmt.pix.height
              << " bytesperline=" << fmt->fmt.pix.bytesperline
              << " sizeimage=" << fmt->fmt.pix.sizeimage << "\n";
    return true;
}

bool AllocateNvmmBuffers(const ProbeOptions& options, std::vector<BufferRecord>* buffers)
{
    NvBufSurf::NvCommonAllocateParams params{};
    params.memType = NVBUF_MEM_SURFACE_ARRAY;
    params.width = options.width;
    params.height = options.height;
    params.layout = NVBUF_LAYOUT_PITCH;
    params.colorFormat = ToNvColor(options.pixelformat);
    params.memtag = NvBufSurfaceTag_CAMERA;

    if (params.colorFormat == NVBUF_COLOR_FORMAT_INVALID)
    {
        std::cerr << "[probe] unsupported pixfmt for NvBufSurf allocation\n";
        return false;
    }

    std::vector<int> fds(options.buffer_count, -1);
    if (NvBufSurf::NvAllocate(&params, options.buffer_count, fds.data()) != 0)
    {
        std::cerr << "[probe] NvBufSurf::NvAllocate failed\n";
        return false;
    }

    buffers->resize(options.buffer_count);
    for (uint32_t i = 0; i < options.buffer_count; ++i)
    {
        (*buffers)[i].dmabuf_fd = fds[i];
        NvBufSurface* surf = nullptr;
        if (NvBufSurfaceFromFd(fds[i], reinterpret_cast<void**>(&surf)) != 0)
        {
            std::cerr << "[probe] NvBufSurfaceFromFd failed for allocated fd=" << fds[i] << "\n";
            return false;
        }
        if (NvBufSurfaceMap(surf, 0, 0, NVBUF_MAP_READ_WRITE) != 0)
        {
            std::cerr << "[probe] NvBufSurfaceMap failed for fd=" << fds[i] << "\n";
            return false;
        }
        (*buffers)[i].mapped_ptr = static_cast<unsigned char*>(surf->surfaceList[0].mappedAddr.addr[0]);
        (*buffers)[i].size = surf->surfaceList[0].dataSize;
        std::cout << "[probe] allocated NvMM buffer index=" << i
                  << " fd=" << fds[i]
                  << " size=" << (*buffers)[i].size << "\n";
    }
    return true;
}

bool RequestAndQueueDmabufBuffers(int fd, const std::vector<BufferRecord>& buffers)
{
    v4l2_requestbuffers req{};
    req.count = static_cast<uint32_t>(buffers.size());
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_DMABUF;
    if (Xioctl(fd, VIDIOC_REQBUFS, &req) < 0)
    {
        perror("VIDIOC_REQBUFS");
        return false;
    }
    if (req.count != buffers.size())
    {
        std::cerr << "[probe] driver allocated buffer count mismatch\n";
        return false;
    }

    for (uint32_t index = 0; index < buffers.size(); ++index)
    {
        v4l2_buffer buf{};
        buf.index = index;
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_DMABUF;
        if (Xioctl(fd, VIDIOC_QUERYBUF, &buf) < 0)
        {
            perror("VIDIOC_QUERYBUF");
            return false;
        }

        buf.m.fd = buffers[index].dmabuf_fd;
        if (Xioctl(fd, VIDIOC_QBUF, &buf) < 0)
        {
            perror("VIDIOC_QBUF");
            return false;
        }
    }
    return true;
}

bool CaptureOneFrameDmabuf(int fd, int timeout_ms, v4l2_buffer* out_buf)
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
    out_buf->memory = V4L2_MEMORY_DMABUF;
    if (Xioctl(fd, VIDIOC_DQBUF, out_buf) < 0)
    {
        perror("VIDIOC_DQBUF");
        Xioctl(fd, VIDIOC_STREAMOFF, &type);
        return false;
    }

    std::cout << "[probe] captured DMABUF frame index=" << out_buf->index
              << " bytesused=" << out_buf->bytesused
              << " sequence=" << out_buf->sequence << "\n";
    Xioctl(fd, VIDIOC_STREAMOFF, &type);
    return true;
}

bool ProbeCudaImport(int dmabuf_fd)
{
    EGLDisplay egl_display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (egl_display == EGL_NO_DISPLAY)
    {
        std::cerr << "[probe] eglGetDisplay failed\n";
        return false;
    }
    if (!eglInitialize(egl_display, nullptr, nullptr))
    {
        std::cerr << "[probe] eglInitialize failed\n";
        return false;
    }

    NvBufSurface* pSurf = nullptr;
    if (NvBufSurfaceFromFd(dmabuf_fd, reinterpret_cast<void**>(&pSurf)) != 0)
    {
        std::cerr << "[probe] NvBufSurfaceFromFd failed on captured fd\n";
        eglTerminate(egl_display);
        return false;
    }

    if (NvBufSurfaceMapEglImage(pSurf, 0) != 0)
    {
        std::cerr << "[probe] NvBufSurfaceMapEglImage failed\n";
        eglTerminate(egl_display);
        return false;
    }

    EGLImageKHR image = static_cast<EGLImageKHR>(pSurf->surfaceList[0].mappedAddr.eglImage);
    if (image == nullptr)
    {
        std::cerr << "[probe] eglImage is null\n";
        eglTerminate(egl_display);
        return false;
    }

    CUresult cu_ret = cuInit(0);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuInit failed: " << static_cast<int>(cu_ret) << "\n";
        NvBufSurfaceUnMapEglImage(pSurf, 0);
        eglTerminate(egl_display);
        return false;
    }

    CUdevice cu_device = 0;
    cu_ret = cuDeviceGet(&cu_device, 0);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuDeviceGet failed: " << static_cast<int>(cu_ret) << "\n";
        NvBufSurfaceUnMapEglImage(pSurf, 0);
        eglTerminate(egl_display);
        return false;
    }

    CUcontext cu_context = nullptr;
    cu_ret = cuCtxCreate(&cu_context, 0, cu_device);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuCtxCreate failed: " << static_cast<int>(cu_ret) << "\n";
        NvBufSurfaceUnMapEglImage(pSurf, 0);
        eglTerminate(egl_display);
        return false;
    }

    CUgraphicsResource resource = nullptr;
    cu_ret = cuGraphicsEGLRegisterImage(&resource, image, CU_GRAPHICS_MAP_RESOURCE_FLAGS_NONE);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuGraphicsEGLRegisterImage failed: " << static_cast<int>(cu_ret) << "\n";
        cuCtxDestroy(cu_context);
        NvBufSurfaceUnMapEglImage(pSurf, 0);
        eglTerminate(egl_display);
        return false;
    }

    cuGraphicsUnregisterResource(resource);
    cuCtxDestroy(cu_context);
    NvBufSurfaceUnMapEglImage(pSurf, 0);
    eglTerminate(egl_display);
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
    std::vector<BufferRecord> buffers;
    v4l2_buffer captured{};

    bool ok = SetControlsIfNeeded(options) &&
              SetFormatIfNeeded(fd, options, &fmt) &&
              AllocateNvmmBuffers(options, &buffers) &&
              RequestAndQueueDmabufBuffers(fd, buffers) &&
              CaptureOneFrameDmabuf(fd, options.timeout_ms, &captured);

    if (!ok)
    {
        for (const auto& b : buffers)
        {
            if (b.dmabuf_fd > 0) NvBufSurf::NvDestroy(b.dmabuf_fd);
        }
        close(fd);
        std::cerr << "[probe] V4L2_MEMORY_DMABUF capture probe: FAILED before CUDA import stage\n";
        return 3;
    }

    ok = ProbeCudaImport(buffers[captured.index].dmabuf_fd);

    for (const auto& b : buffers)
    {
        if (b.dmabuf_fd > 0) NvBufSurf::NvDestroy(b.dmabuf_fd);
    }
    close(fd);

    if (!ok)
    {
        std::cerr << "[probe] V4L2_MEMORY_DMABUF -> NvBufSurface -> CUDA probe: FAILED\n";
        return 4;
    }

    std::cout << "[probe] V4L2_MEMORY_DMABUF -> NvBufSurface -> EGLImage -> CUDA register: PASSED\n";
    return 0;
}
