#include "activity/vision_perception/yolov11/preprocess/yolov11_preprocess.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>

#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <cudaEGL.h>
#include <cuda_runtime.h>
#include <drm/drm_fourcc.h>
#include <linux/videodev2.h>

#include "NvBufSurface.h"

namespace newsys
{

namespace
{

using EglCreateImageKhrFunc =
    EGLImageKHR (*)(EGLDisplay, EGLContext, EGLenum, EGLClientBuffer, const EGLint*);
using EglDestroyImageKhrFunc = EGLBoolean (*)(EGLDisplay, EGLImageKHR);

__device__ inline float ClampFloat(float value, float low, float high)
{
    return fminf(fmaxf(value, low), high);
}

__device__ inline void YuvToRgb(float y, float u, float v, float* r, float* g, float* b)
{
    y = fmaxf(0.0f, y - 16.0f);
    u -= 128.0f;
    v -= 128.0f;

    float rf = 1.164f * y + 1.596f * v;
    float gf = 1.164f * y - 0.392f * u - 0.813f * v;
    float bf = 1.164f * y + 2.017f * u;

    *r = ClampFloat(rf, 0.0f, 255.0f);
    *g = ClampFloat(gf, 0.0f, 255.0f);
    *b = ClampFloat(bf, 0.0f, 255.0f);
}

__device__ inline void SamplePackedYuv(uint32_t pixel_format,
                                       const uint8_t* src,
                                       int src_pitch,
                                       int src_width,
                                       int src_height,
                                       int x,
                                       int y,
                                       float* r,
                                       float* g,
                                       float* b)
{
    x = max(0, min(x, src_width - 1));
    y = max(0, min(y, src_height - 1));
    const int pair_x = x & ~1;
    const uint8_t* row = src + static_cast<size_t>(y) * static_cast<size_t>(src_pitch) + static_cast<size_t>(pair_x) * 2U;

    float y0 = 0.0f;
    float y1 = 0.0f;
    float u = 128.0f;
    float v = 128.0f;

    switch (pixel_format)
    {
    case V4L2_PIX_FMT_UYVY:
        u = static_cast<float>(row[0]);
        y0 = static_cast<float>(row[1]);
        v = static_cast<float>(row[2]);
        y1 = static_cast<float>(row[3]);
        break;
    case V4L2_PIX_FMT_YUYV:
        y0 = static_cast<float>(row[0]);
        u = static_cast<float>(row[1]);
        y1 = static_cast<float>(row[2]);
        v = static_cast<float>(row[3]);
        break;
    case V4L2_PIX_FMT_YVYU:
        y0 = static_cast<float>(row[0]);
        v = static_cast<float>(row[1]);
        y1 = static_cast<float>(row[2]);
        u = static_cast<float>(row[3]);
        break;
    default:
        u = static_cast<float>(row[0]);
        y0 = static_cast<float>(row[1]);
        v = static_cast<float>(row[2]);
        y1 = static_cast<float>(row[3]);
        break;
    }

    const float yv = (x & 1) == 0 ? y0 : y1;
    YuvToRgb(yv, u, v, r, g, b);
}

__global__ void PreprocessKernel(const uint8_t* src,
                                 int src_pitch,
                                 int src_width,
                                 int src_height,
                                 uint32_t pixel_format,
                                 float ratio,
                                 int pad_x,
                                 int pad_y,
                                 int input_size,
                                 float pad_value,
                                 float* dst)
{
    const int out_x = blockIdx.x * blockDim.x + threadIdx.x;
    const int out_y = blockIdx.y * blockDim.y + threadIdx.y;
    if (out_x >= input_size || out_y >= input_size)
    {
        return;
    }

    const int dst_index = out_y * input_size + out_x;
    const float src_x_f = (static_cast<float>(out_x) - static_cast<float>(pad_x)) / ratio;
    const float src_y_f = (static_cast<float>(out_y) - static_cast<float>(pad_y)) / ratio;

    if (src_x_f < 0.0f || src_y_f < 0.0f ||
        src_x_f >= static_cast<float>(src_width) ||
        src_y_f >= static_cast<float>(src_height))
    {
        dst[dst_index] = pad_value;
        dst[static_cast<size_t>(input_size) * input_size + dst_index] = pad_value;
        dst[static_cast<size_t>(2) * input_size * input_size + dst_index] = pad_value;
        return;
    }

    const int src_x = static_cast<int>(src_x_f + 0.5f);
    const int src_y = static_cast<int>(src_y_f + 0.5f);
    float r = 0.0f;
    float g = 0.0f;
    float b = 0.0f;
    SamplePackedYuv(pixel_format, src, src_pitch, src_width, src_height, src_x, src_y, &r, &g, &b);

    const float inv255 = 1.0f / 255.0f;
    dst[dst_index] = r * inv255;
    dst[static_cast<size_t>(input_size) * input_size + dst_index] = g * inv255;
    dst[static_cast<size_t>(2) * input_size * input_size + dst_index] = b * inv255;
}

}  // namespace

namespace
{

uint32_t ToV4l2PixelFormat(uint32_t pixel_format)
{
    switch (pixel_format)
    {
    case 1:
        return V4L2_PIX_FMT_UYVY;
    case 2:
        return V4L2_PIX_FMT_YUYV;
    case 3:
        return V4L2_PIX_FMT_NV16;
    case 4:
        return V4L2_PIX_FMT_NV12;
    default:
        return V4L2_PIX_FMT_UYVY;
    }
}

uint32_t ToDrmFourcc(uint32_t pixel_format)
{
    switch (pixel_format)
    {
    case 1:
        return DRM_FORMAT_UYVY;
    case 2:
        return DRM_FORMAT_YUYV;
    case 3:
        return DRM_FORMAT_NV16;
    case 4:
        return DRM_FORMAT_NV12;
    default:
        return DRM_FORMAT_UYVY;
    }
}

EglCreateImageKhrFunc GetEglCreateImageKhr()
{
    return reinterpret_cast<EglCreateImageKhrFunc>(eglGetProcAddress("eglCreateImageKHR"));
}

EglDestroyImageKhrFunc GetEglDestroyImageKhr()
{
    return reinterpret_cast<EglDestroyImageKhrFunc>(eglGetProcAddress("eglDestroyImageKHR"));
}

}  // namespace

YoloV11Preprocessor::~YoloV11Preprocessor()
{
    if (device_buffer_ != nullptr)
    {
        cudaFree(device_buffer_);
        device_buffer_ = nullptr;
    }
}

bool YoloV11Preprocessor::EnsureBuffer()
{
    if (device_buffer_ != nullptr)
    {
        return true;
    }
    if (device_elements_ == 0)
    {
        return false;
    }
    return cudaMalloc(&device_buffer_, device_elements_ * sizeof(float)) == cudaSuccess;
}

bool YoloV11Preprocessor::Init(uint32_t input_size, uint32_t channels, cudaStream_t stream)
{
    if (input_size == 0 || channels == 0)
    {
        return false;
    }
    input_size_ = input_size;
    channels_ = channels;
    stream_ = stream;
    device_elements_ = static_cast<size_t>(input_size_) * static_cast<size_t>(input_size_) * static_cast<size_t>(channels_);
    return EnsureBuffer();
}

bool YoloV11Preprocessor::Process(const VisionFrameContext& frame,
                                  YoloV11DeviceTensor* tensor,
                                  YoloV11PreprocessMeta* meta)
{
    if (tensor == nullptr || meta == nullptr || device_buffer_ == nullptr)
    {
        return false;
    }
    if (channels_ != 3)
    {
        std::cerr << "[vision][yolov11][preprocess] only 3-channel tensor is supported\n";
        return false;
    }

    CUgraphicsResource resource = nullptr;
    CUeglFrame egl_frame{};
    EGLDisplay display = eglGetDisplay(EGL_DEFAULT_DISPLAY);
    if (display == EGL_NO_DISPLAY)
    {
        std::cerr << "[vision][yolov11][preprocess] eglGetDisplay failed\n";
        return false;
    }
    EGLint major = 0;
    EGLint minor = 0;
    if (eglInitialize(display, &major, &minor) != EGL_TRUE)
    {
        std::cerr << "[vision][yolov11][preprocess] eglInitialize failed\n";
        return false;
    }

    const uint32_t pitch = !frame.plane_strides.empty() ? frame.plane_strides[0] : frame.width * 2U;
    const uint32_t offset = !frame.plane_offsets.empty() ? frame.plane_offsets[0] : 0U;
    const auto egl_create_image = GetEglCreateImageKhr();
    const auto egl_destroy_image = GetEglDestroyImageKhr();
    if (egl_create_image == nullptr || egl_destroy_image == nullptr)
    {
        std::cerr << "[vision][yolov11][preprocess] failed to resolve EGLImage KHR entry points\n";
        eglTerminate(display);
        return false;
    }
    const EGLint attrs[] = {
        EGL_WIDTH, static_cast<EGLint>(frame.width),
        EGL_HEIGHT, static_cast<EGLint>(frame.height),
        EGL_LINUX_DRM_FOURCC_EXT, static_cast<EGLint>(ToDrmFourcc(frame.pixel_format)),
        EGL_DMA_BUF_PLANE0_FD_EXT, static_cast<EGLint>(frame.dmabuf_fd),
        EGL_DMA_BUF_PLANE0_OFFSET_EXT, static_cast<EGLint>(offset),
        EGL_DMA_BUF_PLANE0_PITCH_EXT, static_cast<EGLint>(pitch),
        EGL_NONE
    };
    EGLImageKHR egl_image = egl_create_image(display,
                                             EGL_NO_CONTEXT,
                                             EGL_LINUX_DMA_BUF_EXT,
                                             nullptr,
                                             attrs);
    if (egl_image == EGL_NO_IMAGE_KHR)
    {
        std::cerr << "[vision][yolov11][preprocess] eglCreateImageKHR failed error=0x"
                  << std::hex << eglGetError() << std::dec << "\n";
        eglTerminate(display);
        return false;
    }

    cudaFree(0);
    CUresult cu_ret = cuGraphicsEGLRegisterImage(&resource, egl_image, CU_GRAPHICS_MAP_RESOURCE_FLAGS_NONE);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[vision][yolov11][preprocess] cuGraphicsEGLRegisterImage failed: " << cu_ret << "\n";
        egl_destroy_image(display, egl_image);
        eglTerminate(display);
        return false;
    }

    cu_ret = cuGraphicsResourceGetMappedEglFrame(&egl_frame, resource, 0, 0);
    if (cu_ret != CUDA_SUCCESS)
    {
        std::cerr << "[vision][yolov11][preprocess] cuGraphicsResourceGetMappedEglFrame failed: " << cu_ret << "\n";
        cuGraphicsUnregisterResource(resource);
        egl_destroy_image(display, egl_image);
        eglTerminate(display);
        return false;
    }

    if (egl_frame.frameType != CU_EGL_FRAME_TYPE_PITCH || egl_frame.frame.pPitch[0] == nullptr)
    {
        std::cerr << "[vision][yolov11][preprocess] unsupported EGL frame type\n";
        cuGraphicsUnregisterResource(resource);
        egl_destroy_image(display, egl_image);
        eglTerminate(display);
        return false;
    }

    const int src_width = static_cast<int>(frame.width);
    const int src_height = static_cast<int>(frame.height);
    const int src_pitch = static_cast<int>(egl_frame.pitch);
    const int input_dim = static_cast<int>(input_size_);

    const float ratio = std::min(static_cast<float>(input_dim) / static_cast<float>(src_width),
                                 static_cast<float>(input_dim) / static_cast<float>(src_height));
    const int new_w = std::max(1, static_cast<int>(std::round(static_cast<float>(src_width) * ratio)));
    const int new_h = std::max(1, static_cast<int>(std::round(static_cast<float>(src_height) * ratio)));
    const int pad_x = (input_dim - new_w) / 2;
    const int pad_y = (input_dim - new_h) / 2;
    const float pad_value = 114.0f / 255.0f;

    dim3 threads(16, 16);
    dim3 blocks((input_dim + threads.x - 1) / threads.x,
                (input_dim + threads.y - 1) / threads.y);
    PreprocessKernel<<<blocks, threads, 0, stream_>>>(
        reinterpret_cast<const uint8_t*>(egl_frame.frame.pPitch[0]),
        src_pitch,
        src_width,
        src_height,
        ToV4l2PixelFormat(frame.pixel_format),
        ratio,
        pad_x,
        pad_y,
        input_dim,
        pad_value,
        device_buffer_);

    if (cudaStreamSynchronize(stream_) != cudaSuccess)
    {
        std::cerr << "[vision][yolov11][preprocess] cudaStreamSynchronize failed\n";
        cuGraphicsUnregisterResource(resource);
        egl_destroy_image(display, egl_image);
        eglTerminate(display);
        return false;
    }

    cuGraphicsUnregisterResource(resource);
    egl_destroy_image(display, egl_image);
    eglTerminate(display);

    tensor->device_ptr = device_buffer_;
    tensor->elements = device_elements_;
    tensor->stream = stream_;

    meta->ratio = ratio;
    meta->pad_x = pad_x;
    meta->pad_y = pad_y;
    meta->src_width = src_width;
    meta->src_height = src_height;
    meta->input_width = input_dim;
    meta->input_height = input_dim;
    return true;
}

}  // namespace newsys
