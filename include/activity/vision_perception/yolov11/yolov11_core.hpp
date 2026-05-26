#ifndef NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_CORE_HPP
#define NEW_SYSTEM_ACTIVITY_VISION_PERCEPTION_YOLOV11_CORE_HPP

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <NvInfer.h>
#include <cuda_runtime_api.h>

namespace newsys
{

struct YoloV11Detection
{
    float x1{0.0f};
    float y1{0.0f};
    float x2{0.0f};
    float y2{0.0f};
    float score{0.0f};
    int class_id{-1};
    std::vector<float> keypoints;
};

struct YoloV11PreprocessMeta
{
    float ratio{1.0f};
    int pad_x{0};
    int pad_y{0};
    int src_width{0};
    int src_height{0};
    int input_width{0};
    int input_height{0};
};

struct YoloV11DeviceTensor
{
    float* device_ptr{nullptr};
    size_t elements{0};
    cudaStream_t stream{nullptr};
};

class YoloV11Core final
{
public:
    YoloV11Core();
    ~YoloV11Core();

    bool Init(const std::string& model_root,
              const std::string& model_path,
              uint32_t batch_size,
              float score_threshold,
              uint32_t input_size);

    bool Infer(const YoloV11DeviceTensor& input);

    uint32_t batch_size() const { return batch_size_; }
    uint32_t input_width() const { return input_width_; }
    uint32_t input_height() const { return input_height_; }
    uint32_t input_channels() const { return input_channels_; }
    float score_threshold() const { return score_threshold_; }
    cudaStream_t stream() const { return stream_; }
    YoloV11DeviceTensor output_tensor() const
    {
        return YoloV11DeviceTensor{static_cast<float*>(output_buffer_), output_size_, stream_};
    }
    const nvinfer1::Dims& input_shape() const { return input_shape_; }
    const nvinfer1::Dims& output_shape() const { return output_shape_; }

private:
    class Logger final : public nvinfer1::ILogger
    {
    public:
        void log(Severity severity, const char* msg) noexcept override;
    };

    bool ResolveModelPath(const std::string& model_root,
                          const std::string& model_path,
                          std::string* resolved_path) const;
    bool LoadEngineFromFile(const std::string& engine_path);
    bool BuildEngineFromOnnx(const std::string& onnx_path);
    bool PrepareContextAndBuffers();
    bool SetInputShape();
    std::string BuildDefaultModelPath(const std::string& model_root) const;
    bool EnsureCudaStream();

    Logger logger_;
    std::unique_ptr<nvinfer1::IRuntime> runtime_;
    std::unique_ptr<nvinfer1::ICudaEngine> engine_;
    std::unique_ptr<nvinfer1::IExecutionContext> context_;
    std::vector<void*> output_buffers_;
    void* output_buffer_{nullptr};
    cudaStream_t stream_{nullptr};
    const char* input_name_{nullptr};
    const char* output_name_{nullptr};
    nvinfer1::Dims input_shape_{};
    nvinfer1::Dims output_shape_{};
    uint32_t batch_size_{1};
    uint32_t input_width_{640};
    uint32_t input_height_{640};
    uint32_t input_channels_{3};
    size_t input_size_{0};
    size_t output_size_{0};
    float score_threshold_{0.5f};
    std::string resolved_model_path_;
};

}  // namespace newsys

#endif
