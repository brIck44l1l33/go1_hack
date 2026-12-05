// Низкоуровневый обмен с Go1 Pro строго через форк free-dog-unitree-safety.
//
// Форк — Python-пакет (ucl.go1.Go1Client + штатный Unitree Safety в
// robot_interface). Чтобы не дублировать и не обходить его защиту, этот класс
// встраивает интерпретатор CPython в процесс и вызывает Go1Client напрямую:
// read_telemetry() и send_safe() (PositionLimit -> PowerProtect -> UDP).
//
// ВАЖНО: объект создаётся, используется и уничтожается в ОДНОМ потоке
// (потоке управления). Интерпретатор в процессе может быть только один.
#pragma once

#include <memory>
#include <string>

#include "go1_control/types.hpp"

namespace go1_control
{

struct FreeDogSettings
{
  std::string local_ip = "192.168.123.16";
  int local_port = 8090;
  std::string peer_ip = "192.168.123.10";
  int peer_port = 8007;
  double state_timeout = 0.02;    // с, максимальный возраст LowState
  double command_timeout = 0.05;  // с, максимальный возраст цели (command_at)
  int power_factor = 9;           // Unitree PowerProtect, 1..10
};

enum class SendStatus { Sent, Rejected, PowerTripped };

// CLOCK_MONOTONIC в секундах — те же часы, что time.monotonic() в Python.
double monotonic_now();

class FreeDogClient
{
public:
  explicit FreeDogClient(const FreeDogSettings & settings);
  ~FreeDogClient();
  FreeDogClient(const FreeDogClient &) = delete;
  FreeDogClient & operator=(const FreeDogClient &) = delete;

  // Свежая телеметрия -> true. Ничего не отправляет.
  bool read(RobotState & state);
  // Одна защищённая отправка. command_at — монотонное время создания цели.
  // Rejected: кадр не отправлен (устаревшая телеметрия/команда и т. п.), причина в reason.
  // PowerTripped: сработал PowerProtect, отправлен кадр mode=0, сеанс заблокирован форком.
  SendStatus send(const MotorCommand & command, double command_at, std::string * reason);
  // Явный стартовый пакет mode=0 (может изменить режим приводов!).
  void request_telemetry();
  bool tripped();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace go1_control
