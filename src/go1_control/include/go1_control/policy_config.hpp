// Разбор deploy.yaml, экспортированного unitree_rl_lab.
// Контракт совпадает с go1_rl_controller/policy.py (PolicyConfig).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "go1_control/types.hpp"

namespace go1_control
{

struct ObservationTerm
{
  std::string name;
  int dim = 0;
  int history = 1;
  std::vector<float> scale;
  bool has_clip = false;
  float clip_low = 0.F;
  float clip_high = 0.F;
};

struct PolicyConfig
{
  // observation_to_sdk[i] — индекс SDK для i-го сустава в порядке Isaac
  // (порядок наблюдений). Это joint_ids_map из deploy.yaml.
  std::array<int, kJoints> observation_to_sdk{};
  // action_to_sdk[i] — индекс SDK для i-го выхода актора.
  std::array<int, kJoints> action_to_sdk{};
  double step_dt = 0.02;

  Vec12 kp{};         // порядок SDK (так экспортирует export_deploy_cfg)
  Vec12 kd{};         // порядок SDK
  Vec12 default_q{};  // порядок SDK

  // Всё ниже — в порядке выходов актора.
  Vec12 scale{};
  Vec12 offset{};
  Vec12 target_lower{};
  Vec12 target_upper{};
  Vec12 torque_limits{};
  float target_step = 0.F;
  float raw_clip = 0.F;  // +inf — отсечка выключена
  bool check_torques = false;

  std::array<std::array<float, 2>, 3> command_ranges{};  // vx, vy, wz
  std::vector<ObservationTerm> terms;
  int observation_size = 0;

  static PolicyConfig load(const std::string & path);
};

}  // namespace go1_control
