// Автомат состояний и фильтр целей RL-контроллера. Без ROS и без ввода-вывода:
// узел вызывает update() с каждой новой телеметрией и отправляет результат через форк.
//
//   Idle ──start──► Standing (плавный подъём + выдержка) ──► Policy
//     ▲                 │                                      │
//     └──── Damping ◄───┴──────────── stop / ошибка ───────────┘
//
// Idle: ничего не отправляется. Damping: kp = 0, kd = damp_kd — лапы мягко
// складываются, робот опускается на корпус.
#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "go1_control/policy.hpp"

namespace go1_control
{

enum class Phase { Idle, Standing, Policy, Damping };
const char * to_string(Phase phase);

struct ControllerOptions
{
  double stand_duration = 3.0;   // с, интерполяция от текущей позы к default_q
  double settle_duration = 1.0;  // с, выдержка в default_q перед политикой
  Vec12 stand_kp{};              // порядок SDK
  Vec12 stand_kd{};
  Vec12 run_kp{};                // коэффициенты во время работы политики
  Vec12 run_kd{};
  Vec12 damp_kd{};
};

struct ControllerStats
{
  uint64_t inferences = 0;
  uint64_t torque_rejects = 0;
  uint64_t step_clips = 0;
  uint64_t torque_clamps = 0;     // стойка: тактов, где цель поджата к пределу момента
};

class Controller
{
public:
  Controller(const PolicyConfig & config, std::unique_ptr<Policy> policy, ControllerOptions options);

  Phase phase() const {return phase_;}
  const ControllerStats & stats() const {return stats_;}
  // Монотонное время, когда была вычислена текущая цель (command_at для форка).
  double target_time() const {return target_time_;}
  const Vec12 & last_action() const {return last_action_;}

  // Начать подъём из текущей позы. Возвращает false и причину, если нельзя.
  bool start(double now, const RobotState & state, std::string * reason);
  // Перейти в демпфирование (из любой фазы, кроме Idle).
  void stop(double now);
  // Полный сброс в Idle: больше ничего не отправлять.
  void idle();
  // Только стойка: после подъёма держать default_q и не включать политику
  // (проверка на подвесе). Сброс в false -> политика с чистой историей наблюдений.
  // Включение во время политики -> плавный возврат в стойку (тот же фильтр шага).
  void set_stand_only(bool value) {stand_only_ = value;}
  bool stand_only() const {return stand_only_;}

  // Команда для текущего такта или nullopt (Idle). Цель пересчитывается раз в
  // step_dt; между пересчётами возвращается та же цель (её повторяет цикл отправки).
  std::optional<MotorCommand> update(double now, const RobotState & state, const Vec3 & command);

private:
  // reject_on_torque=true (политика): при превышении момента повторить ВСЮ прошлую цель,
  // как в обучении. false (подъём): поджать цель каждого сустава к пределу момента,
  // иначе под весом цель «замерзает» и собака не встаёт.
  Vec12 filter_target(const Vec12 & goal_action_order, const RobotState & state, const Vec12 & kp,
    const Vec12 & kd, bool reject_on_torque);
  MotorCommand make_command(const Vec12 & kp, const Vec12 & kd) const;

  const PolicyConfig & config_;
  std::unique_ptr<Policy> policy_;
  ControllerOptions options_;
  ObservationBuilder observations_;
  std::vector<float> observation_;

  Phase phase_ = Phase::Idle;
  double phase_started_ = 0;
  double last_tick_ = -1;
  double target_time_ = 0;
  Vec12 initial_q_{};
  Vec12 target_{};  // порядок SDK, последняя принятая цель
  Vec12 last_action_{};
  bool policy_started_ = false;
  bool stand_only_ = false;
  ControllerStats stats_;
};

}  // namespace go1_control
