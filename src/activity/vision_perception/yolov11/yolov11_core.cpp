#include "activity/vision_perception/yolov11/yolov11_core.hpp"

#include <cuda_runtime_api.h>
#include <NvOnnxParser.h>

#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>

namespace newsys
{

namespace fs = std::filesystem;

void YoloV11Core::Logger::log(Severity severity, const char* msg) noexcept
{
    if (severity <= Severity::kINFO)
    {
        std::cout << "[vision][yolov11_core][trt] " << msg << "\n";
    }
}

YoloV11Core::YoloV11Core()
{
    output_buffers_.resize(1, nullptr);
}

YoloV11Core::~YoloV11Core()
{
    if (output_buffer_ != nullptr)
    {
        cudaFree(output_buffer_);
        output_buffer_ = nullptr;
    }
    if (stream_ != nullptr)
    {
        cudaStreamDestroy(stream_);
        stream_ = nullptr;
    }
    context_.reset();
    engine_.reset();
    runtime_.reset();
}

std::string YoloV11Core::BuildDefaultModelPath(const std::string& model_root) const
{
    if (model_root.empty())
    {
        return {};
    }
    return model_root + "/ckpt/yolov11.engine";
}

bool YoloV11Core::EnsureCudaStream()
{
    if (stream_ != nullptr)
    {
        return true;
    }
    return cudaStreamCreate(&stream_) == cudaSuccess;
}

bool YoloV11Core::ResolveModelPath(const std::string& model_root,
                                   const std::string& model_path,
                                   std::string* resolved_path) const
{
    if (resolved_path == nullptr)
    {
        return false;
    }

    const fs::path explicit_path(model_path);
    if (!model_path.empty() && fs::exists(explicit_path))
    {
        *resolved_path = explicit_path.string();
        return true;
    }

    if (!model_root.empty() && !model_path.empty())
    {
        const fs::path joined = fs::path(model_root) / model_path;
        if (fs::exists(joined))
        {
            *resolved_path = joined.string();
            return true;
        }
    }

    const fs::path default_engine = BuildDefaultModelPath(model_root);
    if (!default_engine.empty() && fs::exists(default_engine))
    {
        *resolved_path = default_engine.string();
        return true;
    }

    const fs::path default_onnx = fs::path(model_root) / "ckpt" / "yolov11.onnx";
    if (!model_root.empty() && fs::exists(default_onnx))
    {
        *resolved_path = default_onnx.string();
        return true;
    }

    return false;
}

bool YoloV11Core::LoadEngineFromFile(const std::string& engine_path)
{
    std::ifstream file(engine_path, std::ios::binary);
    if (!file.good())
    {
        std::cerr << "[vision][yolov11_core] failed to open engine: " << engine_path << "\n";
        return false;
    }

    file.seekg(0, std::ios::end);
    const std::streamsize size = file.tellg();
    file.seekg(0, std::ios::beg);

    if (size <= 0)
    {
        std::cerr << "[vision][yolov11_core] empty engine file: " << engine_path << "\n";
        return false;
    }

    std::vector<char> engine_data(static_cast<size_t>(size));
    if (!file.read(engine_data.data(), size))
    {
        std::cerr << "[vision][yolov11_core] failed to read engine: " << engine_path << "\n";
        return false;
    }

    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (runtime_ == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createInferRuntime failed\n";
        return false;
    }

    engine_.reset(runtime_->deserializeCudaEngine(engine_data.data(), static_cast<size_t>(size)));
    if (engine_ == nullptr)
    {
        std::cerr << "[vision][yolov11_core] deserializeCudaEngine failed\n";
        return false;
    }
    return true;
}

bool YoloV11Core::BuildEngineFromOnnx(const std::string& onnx_path)
{
    auto builder = std::unique_ptr<nvinfer1::IBuilder>(nvinfer1::createInferBuilder(logger_));
    if (builder == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createInferBuilder failed\n";
        return false;
    }

    const uint32_t flags = 1U << static_cast<uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH);
    auto network = std::unique_ptr<nvinfer1::INetworkDefinition>(builder->createNetworkV2(flags));
    if (network == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createNetworkV2 failed\n";
        return false;
    }

    auto config = std::unique_ptr<nvinfer1::IBuilderConfig>(builder->createBuilderConfig());
    if (config == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createBuilderConfig failed\n";
        return false;
    }
    config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, 1ULL << 30);
    if (builder->platformHasFastFp16())
    {
        config->setFlag(nvinfer1::BuilderFlag::kFP16);
    }

    auto parser = std::unique_ptr<nvonnxparser::IParser>(nvonnxparser::createParser(*network, logger_));
    if (parser == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createParser failed\n";
        return false;
    }
    if (!parser->parseFromFile(onnx_path.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING)))
    {
        std::cerr << "[vision][yolov11_core] parse ONNX failed: " << onnx_path << "\n";
        return false;
    }

    if (network->getNbInputs() < 1)
    {
        std::cerr << "[vision][yolov11_core] ONNX network has no input\n";
        return false;
    }

    auto* input_tensor = network->getInput(0);
    if (input_tensor != nullptr)
    {
        const auto dims = input_tensor->getDimensions();
        if (dims.nbDims == 4)
        {
            if (dims.d[1] > 0)
            {
                input_channels_ = static_cast<uint32_t>(dims.d[1]);
            }
            if (dims.d[2] > 0)
            {
                input_height_ = static_cast<uint32_t>(dims.d[2]);
            }
            if (dims.d[3] > 0)
            {
                input_width_ = static_cast<uint32_t>(dims.d[3]);
            }
        }
    }

    auto* profile = builder->createOptimizationProfile();
    if (profile == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createOptimizationProfile failed\n";
        return false;
    }

    const std::string input_name = network->getInput(0)->getName();
    nvinfer1::Dims4 profile_dims(static_cast<int32_t>(batch_size_),
                                 static_cast<int32_t>(input_channels_),
                                 static_cast<int32_t>(input_height_),
                                 static_cast<int32_t>(input_width_));
    if (!profile->setDimensions(input_name.c_str(), nvinfer1::OptProfileSelector::kMIN, profile_dims) ||
        !profile->setDimensions(input_name.c_str(), nvinfer1::OptProfileSelector::kOPT, profile_dims) ||
        !profile->setDimensions(input_name.c_str(), nvinfer1::OptProfileSelector::kMAX, profile_dims))
    {
        std::cerr << "[vision][yolov11_core] set profile dimensions failed\n";
        return false;
    }
    if (!config->addOptimizationProfile(profile))
    {
        std::cerr << "[vision][yolov11_core] addOptimizationProfile failed\n";
        return false;
    }

    nvinfer1::IHostMemory* serialized_engine = builder->buildSerializedNetwork(*network, *config);
    if (serialized_engine == nullptr)
    {
        std::cerr << "[vision][yolov11_core] buildSerializedNetwork failed for onnx: " << onnx_path << "\n";
        return false;
    }

    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if (runtime_ == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createInferRuntime failed after onnx build\n";
        delete serialized_engine;
        return false;
    }

    engine_.reset(runtime_->deserializeCudaEngine(serialized_engine->data(), serialized_engine->size()));
    delete serialized_engine;
    if (engine_ == nullptr)
    {
        std::cerr << "[vision][yolov11_core] deserializeCudaEngine failed after serialized build\n";
        return false;
    }
    return true;
}

bool YoloV11Core::SetInputShape()
{
    if (context_ == nullptr || input_name_ == nullptr)
    {
        return false;
    }

    input_shape_.nbDims = 4;
    input_shape_.d[0] = static_cast<int>(batch_size_);
    input_shape_.d[1] = static_cast<int>(input_channels_);
    input_shape_.d[2] = static_cast<int>(input_height_);
    input_shape_.d[3] = static_cast<int>(input_width_);
    return context_->setInputShape(input_name_, input_shape_);
}

bool YoloV11Core::PrepareContextAndBuffers()
{
    if (engine_ == nullptr)
    {
        return false;
    }

    context_.reset(engine_->createExecutionContext());
    if (context_ == nullptr)
    {
        std::cerr << "[vision][yolov11_core] createExecutionContext failed\n";
        return false;
    }

    input_name_ = engine_->getIOTensorName(0);
    output_name_ = engine_->getIOTensorName(1);
    if (input_name_ == nullptr || output_name_ == nullptr)
    {
        std::cerr << "[vision][yolov11_core] failed to fetch I/O tensor names\n";
        return false;
    }

    input_shape_ = engine_->getTensorShape(input_name_);
    if (input_shape_.nbDims == 4)
    {
        if (input_shape_.d[1] > 0)
        {
            input_channels_ = static_cast<uint32_t>(input_shape_.d[1]);
        }
        if (input_shape_.d[2] > 0)
        {
            input_height_ = static_cast<uint32_t>(input_shape_.d[2]);
        }
        if (input_shape_.d[3] > 0)
        {
            input_width_ = static_cast<uint32_t>(input_shape_.d[3]);
        }
    }

    if (!SetInputShape())
    {
        std::cerr << "[vision][yolov11_core] setInputShape failed\n";
        return false;
    }

    output_shape_ = context_->getTensorShape(output_name_);
    if (output_shape_.nbDims <= 0)
    {
        std::cerr << "[vision][yolov11_core] invalid output shape\n";
        return false;
    }

    input_size_ = static_cast<size_t>(batch_size_) * input_channels_ * input_height_ * input_width_;
    output_size_ = 1;
    for (int i = 0; i < output_shape_.nbDims; ++i)
    {
        if (output_shape_.d[i] <= 0)
        {
            std::cerr << "[vision][yolov11_core] output shape is dynamic or invalid\n";
            return false;
        }
        output_size_ *= static_cast<size_t>(output_shape_.d[i]);
    }

    if (cudaMalloc(&output_buffer_, output_size_ * sizeof(float)) != cudaSuccess)
    {
        std::cerr << "[vision][yolov11_core] cudaMalloc output buffer failed\n";
        return false;
    }
    output_buffers_[0] = output_buffer_;

    if (!context_->setTensorAddress(output_name_, output_buffers_[0]))
    {
        std::cerr << "[vision][yolov11_core] setTensorAddress failed\n";
        return false;
    }
    return true;
}

bool YoloV11Core::Init(const std::string& model_root,
                       const std::string& model_path,
                       uint32_t batch_size,
                       float score_threshold,
                       uint32_t input_size)
{
    batch_size_ = batch_size == 0 ? 1U : batch_size;
    score_threshold_ = score_threshold;
    if (input_size > 0)
    {
        input_width_ = input_size;
        input_height_ = input_size;
    }

    if (!EnsureCudaStream())
    {
        std::cerr << "[vision][yolov11_core] create cuda stream failed\n";
        return false;
    }

    if (!ResolveModelPath(model_root, model_path, &resolved_model_path_))
    {
        std::cerr << "[vision][yolov11_core] failed to resolve model path\n";
        return false;
    }

    const fs::path model_fs_path(resolved_model_path_);
    const std::string ext = model_fs_path.extension().string();
    bool ok = false;
    if (ext == ".onnx")
    {
        ok = BuildEngineFromOnnx(resolved_model_path_);
    }
    else
    {
        ok = LoadEngineFromFile(resolved_model_path_);
        if (!ok)
        {
            const fs::path fallback_onnx = fs::path(model_root) / "ckpt" / "yolov11.onnx";
            if (!model_root.empty() && fs::exists(fallback_onnx))
            {
                resolved_model_path_ = fallback_onnx.string();
                ok = BuildEngineFromOnnx(resolved_model_path_);
            }
        }
    }

    if (!ok)
    {
        return false;
    }

    if (!PrepareContextAndBuffers())
    {
        return false;
    }

    std::cout << "[vision][yolov11_core] init success model=" << resolved_model_path_
              << " input=" << input_width_ << "x" << input_height_
              << " batch=" << batch_size_ << "\n";
    return true;
}

bool YoloV11Core::Infer(const YoloV11DeviceTensor& input)
{
    if (context_ == nullptr || output_buffer_ == nullptr)
    {
        return false;
    }

    if (input.device_ptr == nullptr || input.elements != input_size_)
    {
        std::cerr << "[vision][yolov11_core] input size mismatch expect=" << input_size_
                  << " got=" << input.elements << "\n";
        return false;
    }

    const cudaStream_t run_stream = (input.stream != nullptr) ? input.stream : stream_;
    if (input.stream != nullptr && input.stream != stream_)
    {
        if (cudaStreamSynchronize(input.stream) != cudaSuccess)
        {
            std::cerr << "[vision][yolov11_core] synchronize input stream failed\n";
            return false;
        }
    }

    if (!context_->setTensorAddress(input_name_, input.device_ptr) ||
        !context_->setTensorAddress(output_name_, output_buffer_))
    {
        std::cerr << "[vision][yolov11_core] setTensorAddress failed in infer\n";
        return false;
    }

    if (!context_->enqueueV3(run_stream))
    {
        std::cerr << "[vision][yolov11_core] enqueueV3 failed\n";
        return false;
    }
    if (cudaStreamSynchronize(run_stream) != cudaSuccess)
    {
        std::cerr << "[vision][yolov11_core] cudaStreamSynchronize after enqueue failed\n";
        return false;
    }
    return true;
}

}  // namespace newsys
