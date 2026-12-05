// Наблюдения с историей и инференс ONNX-политики.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "go1_control/policy_config.hpp"

namespace go1_control
{

// Проекция мировой гравитации (0, 0, -1) в систему корпуса; кватернион w, x, y, z.
Vec3 projected_gravity(const std::array<float, 4> & quaternion);

// Повторяет ObservationHistory из policy.py и CircularBuffer Isaac Lab:
// clip -> scale; после сброса первый отсчёт повторяется на всю глубину истории.
class ObservationBuilder
{
public:
  explicit ObservationBuilder(const PolicyConfig & config);
  void reset();
  void build(
    const RobotState & state, const Vec3 & command, const Vec12 & last_action,
    std::vector<float> & out);

private:
  const PolicyConfig & config_;
  std::vector<std::vector<float>> buffers_;  // [term][history * dim], старые первыми
  bool initialized_ = false;
};

class Policy
{
public:
  virtual ~Policy() = default;
  virtual Vec12 infer(const std::vector<float> & observation) = 0;
};

// ONNX Runtime, CPU, один поток: для MLP такого размера это доли миллисекунды.
std::unique_ptr<Policy> make_onnx_policy(const std::string & path, int observation_size);

}  // namespace go1_control
