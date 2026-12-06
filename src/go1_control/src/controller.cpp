#include "go1_control/controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go1_control
{

const char * to_string(Phase phase)
{
  switch (phase) {
    case Phase::Idle: return "idle";
    case Phase::Standing: return "standing";
    case Phase::Policy: return "policy";
    case Phase::Damping: return "damping";
  }
  return "unknown";
}

Controller::Controller(
  const PolicyConfig & config, std::unique_ptr<Policy> policy, ControllerOptions options)
: config_(config), policy_(std::move(policy)), options_(options), observations_(config)
{
  if (!policy_) {
    throw std::invalid_argument("policy is required");
  }
  if (!(options_.stand_duration >= 0 && options_.settle_duration >= 0)) {
    throw std::invalid_argument("stand/settle durations must be nonnegative");
  }
}

bool Controller::start(double now, const RobotState & state, std::string * reason)
{
  if (phase_ == Phase::Standing || phase_ == Phase::Policy) {
    if (reason) {*reason = "already running";}
    return false;
  }
  for (int i = 0; i < kJoints; ++i) {
    if (!std::isfinite(state.q[i]) || state.q[i] < kQMin[i] - 0.05F || state.q[i] > kQMax[i] + 0.05F) {
      if (reason) {*reason = std::string("joint ") + kSdkJointNames[i] + " outside limits";}
      return false;
    }
    initial_q_[i] = std::min(std::max(state.q[i], kQMin[i]), kQMax[i]);
  }
  projected_gravity(state.quaternion);  // бросит исключение на битом кватернионе
  target_ = initial_q_;
  last_action_.fill(0.F);
  observations_.reset();
  policy_started_ = false;
  phase_ = Phase::Standing;
  phase_started_ = now;
  last_tick_ = -1;
  target_time_ = now;
  return true;
}

void Controller::stop(double now)
{
  if (phase_ == Phase::Idle) {
    return;
  }
  phase_ = Phase::Damping;
  phase_started_ = now;
}

void Controller::idle()
{
  phase_ = Phase::Idle;
}

Vec12 Controller::filter_target(
  const Vec12 & goal, const RobotState & state, const Vec12 & kp, const Vec12 & kd,
  bool reject_on_torque)
{
  // Тот же фильтр, что в обучении (RateLimitedJointPositionAction) и policy.py:
  // границы -> шаг не больше max_delta от прошлой цели -> проверка моментов.
  Vec12 candidate{};  // порядок актора
  bool clipped = false;
  for (int i = 0; i < kJoints; ++i) {
    const int sdk = config_.action_to_sdk[i];
    const float previous = target_[sdk];
    const float bounded = std::min(std::max(goal[i], config_.target_lower[i]), config_.target_upper[i]);
    const float delta = bounded - previous;
    const float step = std::min(std::max(delta, -config_.target_step), config_.target_step);
    clipped = clipped || step != delta;
    candidate[i] = previous + step;
  }
  if (clipped) {
    ++stats_.step_clips;
  }
  if (config_.check_torques) {
    bool clamped = false;
    for (int i = 0; i < kJoints; ++i) {
      const int sdk = config_.action_to_sdk[i];
      const float limit = config_.torque_limits[i];
      const float torque = kp[sdk] * (candidate[i] - state.q[sdk]) - kd[sdk] * state.dq[sdk];
      if (std::isfinite(torque) && std::abs(torque) <= limit) {
        continue;
      }
      if (reject_on_torque || !(kp[sdk] > 0.F) || !std::isfinite(state.q[sdk]) ||
        !std::isfinite(state.dq[sdk]))
      {
        // Политика: при отказе любой оси повторяется ВСЯ прошлая цель (как в обучении).
        ++stats_.torque_rejects;
        return target_;
      }
      // Подъём: цель, при которой расчётный момент ровно на пределе (со знаком ошибки).
      const float tau = std::min(std::max(torque, -limit), limit);
      const float clamped_target = state.q[sdk] + (tau + kd[sdk] * state.dq[sdk]) / kp[sdk];
      candidate[i] = std::min(std::max(clamped_target, config_.target_lower[i]),
          config_.target_upper[i]);
      clamped = true;
    }
    if (clamped) {
      ++stats_.torque_clamps;
    }
  }
  Vec12 result{};
  for (int i = 0; i < kJoints; ++i) {
    result[config_.action_to_sdk[i]] = candidate[i];
  }
  return result;
}

MotorCommand Controller::make_command(const Vec12 & kp, const Vec12 & kd) const
{
  MotorCommand cmd;
  cmd.q = target_;
  cmd.kp = kp;
  cmd.kd = kd;
  return cmd;
}

std::optional<MotorCommand> Controller::update(
  double now, const RobotState & state, const Vec3 & command)
{
  switch (phase_) {
    case Phase::Idle:
      return std::nullopt;

    case Phase::Damping: {
        // Цель = измеренная поза, kp = 0: только вязкое торможение суставов.
        MotorCommand cmd;
        cmd.q = state.q;
        cmd.kp.fill(0.F);
        cmd.kd = options_.damp_kd;
        target_ = state.q;
        target_time_ = now;
        return cmd;
      }

    case Phase::Standing:
    case Phase::Policy:
      break;
  }

  const bool tick_due = last_tick_ < 0 || now - last_tick_ >= config_.step_dt - 1e-3;  // допуск на дрожание цикла 1 мс
  const double elapsed = now - phase_started_;
  const bool standing = stand_only_ || elapsed < options_.stand_duration + options_.settle_duration;
  const Vec12 & kp = standing ? options_.stand_kp : options_.run_kp;
  const Vec12 & kd = standing ? options_.stand_kd : options_.run_kd;
  if (!tick_due) {
    return make_command(kp, kd);
  }
  // Сохраняем фазу сетки 50 Гц, но не накапливаем отставание после пропусков.
  last_tick_ = (last_tick_ < 0 || now - last_tick_ > 2 * config_.step_dt) ?
    now : last_tick_ + config_.step_dt;
  target_time_ = now;

  if (standing) {
    phase_ = Phase::Standing;
    const double u = options_.stand_duration > 0 ?
      std::min(1.0, elapsed / options_.stand_duration) : 1.0;
    const float s = static_cast<float>(u * u * (3 - 2 * u));
    Vec12 goal{};  // порядок актора
    for (int i = 0; i < kJoints; ++i) {
      const int sdk = config_.action_to_sdk[i];
      goal[i] = initial_q_[sdk] + (config_.default_q[sdk] - initial_q_[sdk]) * s;
    }
    target_ = filter_target(goal, state, kp, kd, false);
    last_action_.fill(0.F);
    policy_started_ = false;  // после стойки политика начинается с чистой истории
    return make_command(kp, kd);
  }

  if (!policy_started_) {
    observations_.reset();
    last_action_.fill(0.F);
    policy_started_ = true;
  }
  phase_ = Phase::Policy;
  Vec3 clipped{};
  for (int k = 0; k < 3; ++k) {
    clipped[k] = std::min(std::max(command[k], config_.command_ranges[k][0]),
        config_.command_ranges[k][1]);
  }
  observations_.build(state, clipped, last_action_, observation_);
  const Vec12 raw = policy_->infer(observation_);
  Vec12 goal{};
  for (int i = 0; i < kJoints; ++i) {
    const float a = std::isfinite(config_.raw_clip) ?
      std::min(std::max(raw[i], -config_.raw_clip), config_.raw_clip) : raw[i];
    goal[i] = config_.offset[i] + config_.scale[i] * a;
    if (!std::isfinite(goal[i])) {
      throw std::runtime_error("non-finite action target");
    }
  }
  target_ = filter_target(goal, state, kp, kd, true);
  last_action_ = raw;  // как в Isaac Lab: сырой выход актора до отсечки
  ++stats_.inferences;
  return make_command(kp, kd);
}

}  // namespace go1_control
