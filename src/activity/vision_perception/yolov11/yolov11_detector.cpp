#include "activity/vision_perception/yolov11/yolov11_detector.hpp"

#include <iostream>

namespace newsys
{

bool YoloV11Detector::Init(const std::string& model_root,
                           const std::string& model_path,
                           uint32_t batch_size,
                           float score_threshold,
                           uint32_t input_size,
                           uint32_t num_classes)
{
    model_root_ = model_root;
    model_path_ = model_path;
    batch_size_ = batch_size == 0 ? 1U : batch_size;
    score_threshold_ = score_threshold;
    iou_threshold_ = 0.45f;
    input_size_ = input_size;
    num_classes_ = num_classes;

    core_ = std::make_unique<YoloV11Core>();
    preprocessor_ = std::make_unique<YoloV11Preprocessor>();
    postprocessor_ = std::make_unique<YoloV11Postprocessor>();
    if (core_ == nullptr || preprocessor_ == nullptr || postprocessor_ == nullptr)
    {
        std::cerr << "[vision][yolov11] failed to allocate modules\n";
        return false;
    }

    if (!core_->Init(model_root_, model_path_, batch_size_, score_threshold_, input_size_))
    {
        std::cerr << "[vision][yolov11] core init failed\n";
        core_.reset();
        preprocessor_.reset();
        postprocessor_.reset();
        return false;
    }

    if (!preprocessor_->Init(core_->input_width(), core_->input_channels(), core_->stream()))
    {
        std::cerr << "[vision][yolov11] preprocessor init failed\n";
        core_.reset();
        preprocessor_.reset();
        postprocessor_.reset();
        return false;
    }

    if (!postprocessor_->Init(num_classes_, score_threshold_, iou_threshold_))
    {
        std::cerr << "[vision][yolov11] postprocessor init failed\n";
        core_.reset();
        preprocessor_.reset();
        postprocessor_.reset();
        return false;
    }

    initialized_ = true;
    std::cout << "[vision][yolov11] init model_root=" << model_root_
              << " model_path=" << model_path_
              << " batch_size=" << batch_size_
              << " score_threshold=" << score_threshold_
              << " input_size=" << input_size_
              << " num_classes=" << num_classes_
              << " input=" << core_->input_width() << "x" << core_->input_height() << "\n";
    return true;
}

bool YoloV11Detector::Detect(const VisionFrameContext& frame, VisionDetections* output)
{
    if (!initialized_ || output == nullptr || core_ == nullptr || preprocessor_ == nullptr || postprocessor_ == nullptr)
    {
        return false;
    }

    output->backend_name = Name();
    output->ok = false;
    output->object_count = 0;
    output->objects.clear();

    if (frame.dmabuf_fd < 0)
    {
        std::cerr << "[vision][yolov11] invalid frame dmabuf fd\n";
        return false;
    }

    YoloV11DeviceTensor tensor;
    YoloV11PreprocessMeta meta;
    if (!preprocessor_->Process(frame, &tensor, &meta))
    {
        std::cerr << "[vision][yolov11] preprocess failed\n";
        return false;
    }

    if (!core_->Infer(tensor))
    {
        std::cerr << "[vision][yolov11] inference failed\n";
        return false;
    }

    output->objects = postprocessor_->Decode(core_->output_tensor(), meta, core_->output_shape());
    output->object_count = static_cast<uint32_t>(output->objects.size());
    output->ok = true;

    std::cout << "[vision][yolov11] detect frame=" << frame.frame_id
              << " camera=" << frame.camera_id
              << " fd=" << frame.dmabuf_fd
              << " token=" << frame.token
              << " size=" << frame.width << "x" << frame.height
              << " objects=" << output->object_count << "\n";
    return true;
}

}  // namespace newsys
