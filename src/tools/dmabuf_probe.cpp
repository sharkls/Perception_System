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
    uint32_t width{1920};
    uint32_t height{1080};
    uint32_t pixelformat{V4L2_PIX_FMT_YUYV};
    uint32_t buffer_count{4};
    int timeout_ms{2000};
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
    if (value == "YUYV")
    {
        return V4L2_PIX_FMT_YUYV;
    }
    if (value == "UYVY")
    {
        return V4L2_PIX_FMT_UYVY;
    }
    if (value == "NV12")
    {
        return V4L2_PIX_FMT_NV12;
    }
    if (value == "MJPG")
    {
        return V4L2_PIX_FMT_MJPEG;
    }
    return V4L2_PIX_FMT_YUYV;
}

void PrintUsage()
{
    std::cout
        << "usage: dmabuf_probe [--device /dev/video0] [--width 1920] [--height 1080]\n"
        << "                    [--pixfmt YUYV|UYVY|NV12|MJPG] [--buffers 4] [--timeout-ms 2000]\n"
        << "                    [--set-format]\n"
        << "                    [--set-controls --bypass-mode 0 --sensor-mode 4 --trig-mode 0 --trig-pin 0xffff0008]\n";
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

bool QueryCapabilities(int fd)
{
    v4l2_capability caps{};
    if (Xioctl(fd, VIDIOC_QUERYCAP, &caps) < 0)
    {
        perror("VIDIOC_QUERYCAP");
        return false;
    }

    std::cout << "[probe] driver=" << caps.driver
              << " card=" << caps.card
              << " bus=" << caps.bus_info << "\n";
    std::cout << "[probe] capabilities=0x" << std::hex << caps.capabilities
              << " device_caps=0x" << caps.device_caps << std::dec << "\n";

    if (!(caps.capabilities & V4L2_CAP_STREAMING))
    {
        std::cerr << "[probe] device does not support streaming\n";
        return false;
    }

    return true;
}

bool SetFormatIfNeeded(int fd, const ProbeOptions& options)
{
    if (!options.set_format)
    {
        return true;
    }

    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    fmt.fmt.pix.width = options.width;
    fmt.fmt.pix.height = options.height;
    fmt.fmt.pix.pixelformat = options.pixelformat;
    fmt.fmt.pix.field = V4L2_FIELD_NONE;

    if (Xioctl(fd, VIDIOC_S_FMT, &fmt) < 0)
    {
        perror("VIDIOC_S_FMT");
        return false;
    }

    std::cout << "[probe] active format width=" << fmt.fmt.pix.width
              << " height=" << fmt.fmt.pix.height
              << " bytesperline=" << fmt.fmt.pix.bytesperline
              << " sizeimage=" << fmt.fmt.pix.sizeimage << "\n";
    return true;
}

bool SetControlsIfNeeded(int fd, const ProbeOptions& options)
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

    v4l2_ext_controls ctrls{};
    v4l2_ext_control ext_ctrl{};
    ext_ctrl.id = V4L2_CID_USER_BASE;
    (void)ctrls;
    (void)ext_ctrl;

    std::string cmd = "v4l2-ctl -d " + options.device +
                      " --set-ctrl " + control_cmd;
    const int ret = std::system(cmd.c_str());
    if (ret != 0)
    {
        std::cerr << "[probe] failed to set controls with command: " << cmd << "\n";
        return false;
    }
    std::cout << "[probe] control command applied: " << control_cmd << "\n";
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

    std::cout << "[probe] requested buffers=" << count
              << " allocated=" << req.count << "\n";
    return req.count > 0;
}

bool ExportDmaBufs(int fd, uint32_t count, std::vector<int>* exported_fds)
{
    exported_fds->clear();
    exported_fds->reserve(count);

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

        exported_fds->push_back(expbuf.fd);
        std::cout << "[probe] exported dma-buf index=" << i
                  << " fd=" << expbuf.fd << "\n";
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

bool StreamOnce(int fd, int timeout_ms)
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
        std::cerr << "[probe] poll timeout or error, ret=" << poll_ret
                  << " errno=" << errno << " (" << strerror(errno) << ")\n";
        Xioctl(fd, VIDIOC_STREAMOFF, &type);
        return false;
    }

    v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory = V4L2_MEMORY_MMAP;

    if (Xioctl(fd, VIDIOC_DQBUF, &buf) < 0)
    {
        perror("VIDIOC_DQBUF");
        Xioctl(fd, VIDIOC_STREAMOFF, &type);
        return false;
    }

    std::cout << "[probe] captured frame index=" << buf.index
              << " bytesused=" << buf.bytesused
              << " sequence=" << buf.sequence << "\n";

    if (Xioctl(fd, VIDIOC_QBUF, &buf) < 0)
    {
        perror("VIDIOC_QBUF(requeue)");
        Xioctl(fd, VIDIOC_STREAMOFF, &type);
        return false;
    }

    if (Xioctl(fd, VIDIOC_STREAMOFF, &type) < 0)
    {
        perror("VIDIOC_STREAMOFF");
        return false;
    }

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

    const int fd = open(options.device.c_str(), O_RDWR | O_NONBLOCK);
    if (fd < 0)
    {
        perror("open");
        return 2;
    }

    std::vector<int> exported_fds;
    bool ok = QueryCapabilities(fd) &&
              SetControlsIfNeeded(fd, options) &&
              SetFormatIfNeeded(fd, options) &&
              RequestBuffers(fd, options.buffer_count) &&
              ExportDmaBufs(fd, options.buffer_count, &exported_fds) &&
              QueueAllBuffers(fd, options.buffer_count) &&
              StreamOnce(fd, options.timeout_ms);

    for (int dma_fd : exported_fds)
    {
        close(dma_fd);
    }
    close(fd);

    if (!ok)
    {
        std::cerr << "[probe] DMA-BUF zero-copy prerequisite check: FAILED\n";
        return 3;
    }

    std::cout << "[probe] DMA-BUF zero-copy prerequisite check: PASSED\n";
    return 0;
}
