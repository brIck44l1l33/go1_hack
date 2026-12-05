// Общие типы go1_control. Все векторы суставов, если не сказано иное,
// хранятся в порядке SDK: FR, FL, RR, RL; в каждой лапе hip, thigh, calf.
#pragma once

#include <array>
#include <cstdint>

namespace go1_control
{

constexpr int kJoints = 12;
using Vec12 = std::array<float, kJoints>;
using Vec3 = std::array<float, 3>;

extern const std::array<const char *, kJoints> kSdkJointNames;
// Пределы суставов из контракта T2 (те же, что в go1_rl_controller и обучении).
extern const Vec12 kQMin;
extern const Vec12 kQMax;
extern const Vec12 kTorqueLimits;

// Телеметрия LowState, уже проверенная форком FreeDog (CRC, свежесть, tick).
struct RobotState
{
  Vec12 q{};
  Vec12 dq{};
  Vec12 tau_est{};
  std::array<float, 4> quaternion{1.F, 0.F, 0.F, 0.F};  // w, x, y, z
  Vec3 gyroscope{};
  Vec3 accelerometer{};
  Vec3 rpy{};
  std::array<int16_t, 4> foot_force{};
  uint32_t tick = 0;
  std::array<uint8_t, 40> wireless_remote{};
};

// Команда 12 приводам: mode=10, dq=0, tau=0 подставляются при отправке.
struct MotorCommand
{
  Vec12 q{};
  Vec12 kp{};
  Vec12 kd{};
};

}  // namespace go1_control
