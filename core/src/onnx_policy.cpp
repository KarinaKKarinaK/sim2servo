#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <array>
#include <stdexcept>
#include <string>

#include "sim2servo/policy.hpp"

namespace sim2servo {
namespace {

std::size_t flat_size(const Ort::ConstTensorTypeAndShapeInfo& info, const char* what) {
  if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
    throw std::runtime_error(std::string("ONNX policy: ") + what + " must be float32");
  }
  const auto shape = info.GetShape();
  if (shape.empty() || shape.back() <= 0) {
    throw std::runtime_error(std::string("ONNX policy: ") + what + " needs a fixed last dimension");
  }
  return static_cast<std::size_t>(shape.back());
}

class OnnxPolicy final : public Policy {
 public:
  explicit OnnxPolicy(const std::filesystem::path& path)
      : env_(ORT_LOGGING_LEVEL_WARNING, "sim2servo"), session_(nullptr) {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_ = Ort::Session(env_, path.c_str(), options);
    if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1) {
      throw std::runtime_error("ONNX policy: need exactly one input and one output");
    }
    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_.GetInputNameAllocated(0, allocator).get();
    output_name_ = session_.GetOutputNameAllocated(0, allocator).get();
    input_size_ = flat_size(session_.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo(), "input");
    output_size_ = flat_size(session_.GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo(), "output");
    // Input and output tensors wrap these buffers and are reused every tick.
    in_buf_.resize(input_size_);
    out_buf_.resize(output_size_);
    const std::array<int64_t, 2> in_shape{1, static_cast<int64_t>(input_size_)};
    const std::array<int64_t, 2> out_shape{1, static_cast<int64_t>(output_size_)};
    input_ = Ort::Value::CreateTensor<float>(memory_, in_buf_.data(), in_buf_.size(),
                                             in_shape.data(), in_shape.size());
    output_ = Ort::Value::CreateTensor<float>(memory_, out_buf_.data(), out_buf_.size(),
                                              out_shape.data(), out_shape.size());
  }

  [[nodiscard]] std::size_t input_size() const override { return input_size_; }
  [[nodiscard]] std::size_t output_size() const override { return output_size_; }

  void act(const std::vector<float>& obs, std::vector<float>& action) override {
    if (obs.size() != input_size_) throw std::invalid_argument("ONNX policy: wrong input size");
    action.resize(output_size_);
    std::copy(obs.begin(), obs.end(), in_buf_.begin());
    const char* in_names[] = {input_name_.c_str()};
    const char* out_names[] = {output_name_.c_str()};
    session_.Run(run_options_, in_names, &input_, 1, out_names, &output_, 1);
    std::copy(out_buf_.begin(), out_buf_.end(), action.begin());
  }

 private:
  Ort::Env env_;
  Ort::Session session_;
  Ort::MemoryInfo memory_ = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  std::string input_name_;
  std::string output_name_;
  std::size_t input_size_ = 0;
  std::size_t output_size_ = 0;
  std::vector<float> in_buf_;
  std::vector<float> out_buf_;
  Ort::Value input_{nullptr};
  Ort::Value output_{nullptr};
  Ort::RunOptions run_options_;
};

}  // namespace

std::unique_ptr<Policy> load_onnx_policy(const std::filesystem::path& path) {
  try {
    return std::make_unique<OnnxPolicy>(path);
  } catch (const Ort::Exception& e) {
    throw std::runtime_error(std::string("ONNX policy: ") + e.what());
  }
}

}  // namespace sim2servo
