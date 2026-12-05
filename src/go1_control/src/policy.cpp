#include "go1_control/policy.hpp"

#include <onnxruntime_cxx_api.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go1_control
{

Vec3 projected_gravity(const std::array<float, 4> & quaternion)
{
  double w = quaternion[0], x = quaternion[1], y = quaternion[2], z = quaternion[3];
  const double norm = std::sqrt(w * w + x * x + y * y + z * z);
  if (!std::isfinite(norm) || norm < 1e-6) {
    throw std::runtime_error("invalid IMU quaternion");
  }
  w /= norm;
  x /= norm;
  y /= norm;
  z /= norm;
  return {static_cast<float>(2 * (w * y - x * z)),
    static_cast<float>(-2 * (y * z + w * x)),
    static_cast<float>(2 * (x * x + y * y) - 1)};
}

ObservationBuilder::ObservationBuilder(const PolicyConfig & config)
: config_(config)
{
  for (const auto & term : config_.terms) {
    buffers_.emplace_back(static_cast<size_t>(term.dim * term.history), 0.F);
  }
}

void ObservationBuilder::reset()
{
  initialized_ = false;
}

void ObservationBuilder::build(
  const RobotState & state, const Vec3 & command, const Vec12 & last_action,
  std::vector<float> & out)
{
  const Vec3 gravity = projected_gravity(state.quaternion);
  float value[kJoints];
  out.resize(static_cast<size_t>(config_.observation_size));
  size_t cursor = 0;
  for (size_t t = 0; t < config_.terms.size(); ++t) {
    const auto & term = config_.terms[t];
    const int dim = term.dim;
    if (term.name == "base_ang_vel") {
      std::copy(state.gyroscope.begin(), state.gyroscope.end(), value);
    } else if (term.name == "projected_gravity") {
      std::copy(gravity.begin(), gravity.end(), value);
    } else if (term.name == "velocity_commands") {
      std::copy(command.begin(), command.end(), value);
    } else if (term.name == "joint_pos_rel") {
      for (int i = 0; i < kJoints; ++i) {
        const int sdk = config_.observation_to_sdk[i];
        value[i] = state.q[sdk] - config_.default_q[sdk];
      }
    } else if (term.name == "joint_vel_rel") {
      for (int i = 0; i < kJoints; ++i) {
        value[i] = state.dq[config_.observation_to_sdk[i]];
      }
    } else {  // last_action: сырые выходы актора в порядке актора
      std::copy(last_action.begin(), last_action.end(), value);
    }
    for (int i = 0; i < dim; ++i) {
      float v = value[i];
      if (!std::isfinite(v)) {
        throw std::runtime_error("non-finite observation term " + term.name);
      }
      if (term.has_clip) {
        v = std::min(std::max(v, term.clip_low), term.clip_high);
      }
      value[i] = v * term.scale[static_cast<size_t>(i)];  // Isaac Lab: clip, затем scale
    }
    auto & buffer = buffers_[t];
    if (!initialized_) {
      for (int h = 0; h < term.history; ++h) {
        std::copy(value, value + dim, buffer.begin() + h * dim);
      }
    } else {
      std::copy(buffer.begin() + dim, buffer.end(), buffer.begin());
      std::copy(value, value + dim, buffer.end() - dim);
    }
    std::copy(buffer.begin(), buffer.end(), out.begin() + static_cast<long>(cursor));
    cursor += buffer.size();
  }
  initialized_ = true;
}

namespace
{

class OnnxPolicy : public Policy
{
public:
  OnnxPolicy(const std::string & path, int observation_size)
  : env_(ORT_LOGGING_LEVEL_WARNING, "go1_control"),
    session_(nullptr),
    memory_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),
    observation_size_(observation_size)
  {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    options.SetInterOpNumThreads(1);
    options.SetExecutionMode(ORT_SEQUENTIAL);
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    session_ = Ort::Session(env_, path.c_str(), options);
    if (session_.GetInputCount() != 1 || session_.GetOutputCount() != 1) {
      throw std::runtime_error("policy must have one input and one output");
    }
    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_.GetInputNameAllocated(0, allocator).get();
    output_name_ = session_.GetOutputNameAllocated(0, allocator).get();
    // TypeInfo должен жить, пока читаем из него форму (иначе висячая ссылка).
    const Ort::TypeInfo in_info = session_.GetInputTypeInfo(0);
    const Ort::TypeInfo out_info = session_.GetOutputTypeInfo(0);
    const auto in = in_info.GetTensorTypeAndShapeInfo();
    const auto out = out_info.GetTensorTypeAndShapeInfo();
    const auto in_shape = in.GetShape();
    const auto out_shape = out.GetShape();
    if (in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || in_shape.size() != 2 ||
      in_shape[1] != observation_size)
    {
      throw std::runtime_error(
              "policy input must be float32 [1, " + std::to_string(observation_size) + "]");
    }
    if (out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT || out_shape.size() != 2 ||
      out_shape[1] != kJoints)
    {
      throw std::runtime_error("policy output must be float32 [1, 12]");
    }
    input_.assign(static_cast<size_t>(observation_size), 0.F);
  }

  Vec12 infer(const std::vector<float> & observation) override
  {
    if (observation.size() != static_cast<size_t>(observation_size_)) {
      throw std::runtime_error("observation size mismatch");
    }
    std::copy(observation.begin(), observation.end(), input_.begin());
    const std::array<int64_t, 2> in_shape{1, observation_size_};
    const std::array<int64_t, 2> out_shape{1, kJoints};
    Vec12 result{};
    Ort::Value in = Ort::Value::CreateTensor<float>(
      memory_, input_.data(), input_.size(), in_shape.data(), in_shape.size());
    Ort::Value out = Ort::Value::CreateTensor<float>(
      memory_, result.data(), result.size(), out_shape.data(), out_shape.size());
    const char * in_names[] = {input_name_.c_str()};
    const char * out_names[] = {output_name_.c_str()};
    session_.Run(Ort::RunOptions{nullptr}, in_names, &in, 1, out_names, &out, 1);
    for (float v : result) {
      if (!std::isfinite(v)) {
        throw std::runtime_error("non-finite policy output");
      }
    }
    return result;
  }

private:
  Ort::Env env_;
  Ort::Session session_;
  Ort::MemoryInfo memory_;
  int observation_size_;
  std::string input_name_;
  std::string output_name_;
  std::vector<float> input_;
};

}  // namespace

std::unique_ptr<Policy> make_onnx_policy(const std::string & path, int observation_size)
{
  return std::make_unique<OnnxPolicy>(path, observation_size);
}

}  // namespace go1_control
