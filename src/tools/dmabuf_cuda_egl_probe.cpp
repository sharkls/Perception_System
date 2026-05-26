#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <cuda.h>
#include <cudaEGL.h>
#include <drm/drm_fourcc.h>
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

namespace
{

struct ProbeOptions
{
    std::string device{"/dev/video0"};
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
    if (value == "NV16") return V4L2_PIX_FMT_NV16;
    if (value == "MJPG") return V4L2_PIX_FMT_MJPEG;
    return V4L2_PIX_FMT_YUYV;
}

uint32_t ParseDrmFourcc(const std::string& value)
{
    if (value == "YUYV") return DRM_FORMAT_YUYV;
    if (value == "UYVY") return DRM_FORMAT_UYVY;
    if (value == "NV12") return DRM_FORMAT_NV12;
    if (value == "NV16") return DRM_FORMAT_NV16;
    return DRM_FORMAT_YUYV;
}

void PrintUsage()
{
    std::cout
        << "usage: dmabuf_cuda_egl_probe --device /dev/video1 [--set-controls --bypass-mode 0 --sensor-mode 4 --trig-mode 0 --trig-pin 0xffff0008]\n"
        << "                              [--set-format --width 3840 --height 2160 --pixfmt UYVY|NV16 --drm-fourcc UYVY|NV16]\n";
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

    std::string cmd = "v4l2-ctl -d " + options.device + " --set-ctrl " + control_cmd;
    const int ret = std::system(cmd.c_str());
    if (ret != 0)
    {
        std::cerr << "[probe] failed to set controls with command: " << cmd << "\n";
        return false;
    }
    return true;
}

bool SetFormatIfNeeded(int fd, const ProbeOptions& options, v4l2_format* active_fmt)
{
    memset(active_fmt, 0, sizeof(*active_fmt));
    active_fmt->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

    if (options.set_format)
    {
        active_fmt->fmt.pix.width = options.width;
        active_fmt->fmt.pix.height = options.height;
        active_fmt->fmt.pix.pixelformat = options.pixelformat;
        active_fmt->fmt.pix.field = V4L2_FIELD_NONE;
        if (Xioctl(fd, VIDIOC_S_FMT, active_fmt) < 0)
        {
            perror("VIDIOC_S_FMT");
            return false;
        }
    }
    else
    {
        if (Xioctl(fd, VIDIOC_G_FMT, active_fmt) < 0)
        {
            perror("VIDIOC_G_FMT");
            return false;
        }
    }

    std::cout << "[probe] format width=" << active_fmt->fmt.pix.width
              << " height=" << active_fmt->fmt.pix.height
              << " bytesperline=" << active_fmt->fmt.pix.bytesperline
              << " sizeimage=" << active_fmt->fmt.pix.sizeimage << "\n";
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
    std::cout << "[probe] requested buffers=" << count << " allocated=" << req.count << "\n";
    return req.count > 0;
}

bool ExportDmaBufs(int fd, uint32_t count, std::vector<int>* fds)
{
    for (uint32_t i = 0; i < count; ++i)
    {
        v4l2_exportbuffer expbuf{};
        expbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        expbuf.index = i;
        expbuf.plane = 0;
        expbuf.flags = O_CLOEXEC;

        if (Xioctl(fd, VIDIOC_EXPBUF, &expbuf) < 0)
        {
            std::cerr << "[probe] VIDIOC_EXPBUF failed at index=" << i
                      << " errno=" << errno << " (" << strerror(errno) << ")\n";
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

bool CreateEglImageFromDmabuf(EGLDisplay display,
                              int dma_fd,
                              uint32_t width,
                              uint32_t height,
                              uint32_t fourcc,
                              uint32_t stride,
                              EGLImageKHR* out_image)
{
    auto eglCreateImageKHRProc =
        reinterpret_cast<PFNEGLCREATEIMAGEKHRPROC>(eglGetProcAddress("eglCreateImageKHR"));
    if (eglCreateImageKHRProc == nullptr)
    {
        std::cerr << "[probe] eglCreateImageKHR not available\n";
        return false;
    }

    std::vector<EGLint> attrs;
    attrs.push_back(EGL_WIDTH);
    attrs.push_back(static_cast<EGLint>(width));
    attrs.push_back(EGL_HEIGHT);
    attrs.push_back(static_cast<EGLint>(height));
    attrs.push_back(EGL_LINUX_DRM_FOURCC_EXT);
    attrs.push_back(static_cast<EGLint>(fourcc));

    attrs.push_back(EGL_DMA_BUF_PLANE0_FD_EXT);
    attrs.push_back(dma_fd);
    attrs.push_back(EGL_DMA_BUF_PLANE0_OFFSET_EXT);
    attrs.push_back(0);
    attrs.push_back(EGL_DMA_BUF_PLANE0_PITCH_EXT);
    attrs.push_back(static_cast<EGLint>(stride));

    if (fourcc == DRM_FORMAT_NV16)
    {
        attrs.push_back(EGL_DMA_BUF_PLANE1_FD_EXT);
        attrs.push_back(dma_fd);
        attrs.push_back(EGL_DMA_BUF_PLANE1_OFFSET_EXT);
        attrs.push_back(static_cast<EGLint>(width * height));
        attrs.push_back(EGL_DMA_BUF_PLANE1_PITCH_EXT);
        attrs.push_back(static_cast<EGLint>(stride));
    }

    attrs.push_back(EGL_NONE);

    *out_image = eglCreateImageKHRProc(display, EGL_NO_CONTEXT, EGL_LINUX_DMA_BUF_EXT, nullptr, attrs.data());
    if (*out_image == EGL_NO_IMAGE_KHR)
    {
        std::cerr << "[probe] eglCreateImageKHR failed, eglError=0x" << std::hex << eglGetError() << std::dec << "\n";
        return false;
    }
    return true;
}

bool RegisterEglImageToCuda(EGLImageKHR image, CUgraphicsResource* out_resource)
{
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

    cu_ret = cuGraphicsEGLRegisterImage(out_resource, image, CU_GRAPHICS_MAP_RESOURCE_FLAGS_NONE);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[probe] cuGraphicsEGLRegisterImage failed: " << static_cast<int>(cu_ret) << "\n";
        cuCtxDestroy(cu_context);
        return false;
    }

    cuGraphicsUnregisterResource(*out_resource);
    cuCtxDestroy(cu_context);
    return true;
}

}  // namespace

int main(int argc, char** argv)
{
    ProbeOptions options;
    if (!ParseArgs(argc, argv, &options))
    {
        return 1;
    }

    const int v4l2_fd = open(options.device.c_str(), O_RDWR | O_NONBLOCK);
    if (v4l2_fd < 0)
    {
        perror("open");
        return 2;
    }

    v4l2_format fmt{};
    std::vector<int> dma_fds;
    v4l2_buffer captured{};
    bool ok = SetControlsIfNeeded(options) &&
              SetFormatIfNeeded(v4l2_fd, options, &fmt) &&
              RequestBuffers(v4l2_fd, options.buffer_count) &&
              ExportDmaBufs(v4l2_fd, options.buffer_count, &dma_fds) &&
              QueueAllBuffers(v4l2_fd, options.buffer_count) &&
              CaptureOneFrame(v4l2_fd, options.timeout_ms, &captured);

    if (!ok)
    {
        for (int fd : dma_fds) close(fd);
        close(v4l2_fd);
        std::cerr << "[probe] DMA-BUF -> CUDA/EGL probe: FAILED before EGL/CUDA stage\n";
        return 3;
    }

    EGLDisplay egl_display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (egl_display == EGL_NO_DISPLAY)
    {
        std::cerr << "[probe] eglGetDisplay failed\n";
        return 4;
    }

    EGLint major = 0;
    EGLint minor = 0;
    if (!eglInitialize(egl_display, &major, &minor))
    {
        std::cerr << "[probe] eglInitialize failed, eglError=0x" << std::hex << eglGetError() << std::dec << "\n";
        return 5;
    }

    EGLImageKHR egl_image = EGL_NO_IMAGE_KHR;
    ok = CreateEglImageFromDmabuf(
        egl_display,
        dma_fds[captured.index],
        fmt.fmt.pix.width,
        fmt.fmt.pix.height,
        options.drm_fourcc,
        fmt.fmt.pix.bytesperline,
        &egl_image);

    if (!ok)
    {
        eglTerminate(egl_display);
        for (int fd : dma_fds) close(fd);
        close(v4l2_fd);
        std::cerr << "[probe] DMA-BUF -> CUDA/EGL probe: FAILED at EGL import stage\n";
        return 6;
    }

    CUgraphicsResource resource = nullptr;
    ok = RegisterEglImageToCuda(egl_image, &resource);

    auto eglDestroyImageKHRProc =
        reinterpret_cast<PFNEGLDESTROYIMAGEKHRPROC>(eglGetProcAddress("eglDestroyImageKHR"));
    if (eglDestroyImageKHRProc != nullptr && egl_image != EGL_NO_IMAGE_KHR)
    {
        eglDestroyImageKHRProc(egl_display, egl_image);
    }
    eglTerminate(egl_display);

    for (int fd : dma_fds) close(fd);
    close(v4l2_fd);

    if (!ok)
    {
        std::cerr << "[probe] DMA-BUF -> CUDA/EGL probe: FAILED at CUDA import stage\n";
        return 7;
    }

    std::cout << "[probe] DMA-BUF -> EGLImage -> CUDA register: PASSED\n";
    return 0;
}
