#include "go1_control/free_dog_client.hpp"

#include <pybind11/embed.h>
#include <pybind11/stl.h>

#include <ctime>
#include <stdexcept>
#include <vector>

namespace py = pybind11;

namespace go1_control
{

double monotonic_now()
{
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

namespace
{

// Тонкая прослойка: одна Python-функция на такт чтения и одна на отправку,
// чтобы не гонять 12 объектов через границу C++/Python по отдельности.
// Вся защита — внутри Go1Client.send_safe() форка, здесь ничего не обходится.
const char * const kBridge = R"PY(
import socket
from time import monotonic, time

import ucl.go1 as _go1
import ucl.unitree_safety as _safety
from ucl.go1 import Go1Client, SendResult
from ucl.complex import motorCmd
from ucl.unitree_safety import Rejected

# ---------------------------------------------------------------------------
# Производительность на Jetson Nano. MCU шлёт LowState 1 кГц, а Go1Client._poll()
# разбирает (CRC + parseData на Python, ~1 мс на Cortex-A57) КАЖДЫЙ кадр, затем
# read_telemetry() и Go1Safety.build() разбирают тот же кадр ещё раз. На Nano это
# съедает весь процессор: такт 9 мс вместо 5, сотни overruns.
# Исправление без изменения правил защиты:
#   * разбор одного и того же кадра кешируется (одна запись);
#   * _poll вычитывает очередь, но разбирает только самый новый подходящий кадр.
#     Проверки те же: отправитель, усечение, метка ядра, свежесть, CRC/формат,
#     монотонность tick относительно последнего принятого кадра.
_orig_decode = _safety.decode_low_state
_last = [None, None]

def _decode_cached(packet):
    if _last[0] is not None and (packet is _last[0] or packet == _last[0]):
        return _last[1]
    state = _orig_decode(packet)
    _last[0], _last[1] = packet, state
    return state

_safety.decode_low_state = _decode_cached
_go1.decode_low_state = _decode_cached

def _poll_latest(self):
    candidates = []
    for _ in range(256):
        try:
            packet, ancillary, flags, sender = self._socket.recvmsg(
                820, socket.CMSG_SPACE(_go1._TIMEVAL.size))
        except BlockingIOError:
            break
        if sender != self._peer or flags & (socket.MSG_TRUNC | socket.MSG_CTRUNC):
            continue
        stamp = next((data for level, kind, data in ancillary
                      if level == socket.SOL_SOCKET and kind == _go1._TIMESTAMP), None)
        if stamp is None or len(stamp) != _go1._TIMEVAL.size:
            continue
        seconds, microseconds = _go1._TIMEVAL.unpack(stamp)
        wall_stamp = seconds + microseconds / 1e6
        wall_now, now = time(), monotonic()
        if wall_stamp > wall_now:
            continue
        received_at = min(wall_stamp - self._clock_offset, now - (wall_now - wall_stamp))
        if not 0 <= now - received_at <= self._state_timeout:
            continue
        candidates.append((packet, received_at))
    for packet, received_at in reversed(candidates):
        try:
            state = _decode_cached(packet)
        except Rejected:
            continue
        if self._latest is not None:
            if not 0 < (state.tick - self._latest[2]) % (1 << 32) < (1 << 31):
                break  # самый новый подходящий кадр не новее принятого: ждём следующий
        self._latest = packet, received_at, state.tick
        break
    if self._latest is not None and monotonic() - self._latest[1] <= self._state_timeout:
        return self._latest
    return None

Go1Client._poll = _poll_latest

def open_client(local_ip, local_port, peer_ip, peer_port, state_timeout,
                command_timeout, power_factor):
    return Go1Client(local=(local_ip, local_port), peer=(peer_ip, peer_port),
                     state_timeout=state_timeout, command_timeout=command_timeout,
                     power_factor=power_factor)

def read(client):
    s = client.read_telemetry()
    if s is None:
        return None
    m = s.motorState[:12]
    i = s.imu
    return ([x.q for x in m], [x.dq for x in m], [x.tauEst for x in m],
            list(i.quaternion), list(i.gyroscope), list(i.accelerometer), list(i.rpy),
            [int(v) for v in s.footForce], int(s.tick), bytes(s.wirelessRemote))

def send(client, q, kp, kd, command_at):
    commands = [motorCmd(mode=10, q=q[k], dq=0.0, tau=0.0, Kp=kp[k], Kd=kd[k])
                for k in range(12)]
    try:
        result = client.send_safe(commands, command_at=command_at)
    except Rejected as error:
        return 2, str(error)
    return (1, "power protection latched") if result is SendResult.POWER_TRIPPED else (0, "")
)PY";

template<size_t N>
void copy_floats(const py::handle & src, std::array<float, N> & dst, const char * name)
{
  const auto v = src.cast<std::vector<double>>();
  if (v.size() != N) {
    throw std::runtime_error(std::string("LowState field ") + name + " has wrong size");
  }
  for (size_t i = 0; i < N; ++i) {
    dst[i] = static_cast<float>(v[i]);
  }
}

}  // namespace

struct __attribute__((visibility("hidden"))) FreeDogClient::Impl
{
  // Интерпретатор объявлен первым: уничтожается последним, после Python-объектов.
  // Обработчики сигналов Python не ставим — SIGINT остаётся за rclcpp.
  py::scoped_interpreter interpreter{false};
  py::module_ bridge;
  py::object client;
  py::object read_fn;
  py::object send_fn;
};

FreeDogClient::FreeDogClient(const FreeDogSettings & s)
: impl_(std::make_unique<Impl>())
{
  try {
    impl_->bridge = py::module_::import("types").attr("ModuleType")("go1_control_bridge");
    py::exec(kBridge, impl_->bridge.attr("__dict__"));
    impl_->client = impl_->bridge.attr("open_client")(
      s.local_ip, s.local_port, s.peer_ip, s.peer_port, s.state_timeout, s.command_timeout,
      s.power_factor);
    impl_->read_fn = impl_->bridge.attr("read");
    impl_->send_fn = impl_->bridge.attr("send");
  } catch (const py::error_already_set & e) {
    throw std::runtime_error(std::string("free-dog-unitree-safety: ") + e.what());
  }
}

FreeDogClient::~FreeDogClient()
{
  try {
    if (impl_ && impl_->client) {
      impl_->client.attr("close")();
    }
  } catch (...) {
  }
  if (impl_) {
    impl_->send_fn = py::object();
    impl_->read_fn = py::object();
    impl_->client = py::object();
    impl_->bridge = py::module_();
  }
}

bool FreeDogClient::read(RobotState & state)
{
  py::object result;
  try {
    result = impl_->read_fn(impl_->client);
  } catch (const py::error_already_set & e) {
    throw std::runtime_error(std::string("read_telemetry: ") + e.what());
  }
  if (result.is_none()) {
    return false;
  }
  const auto t = result.cast<py::tuple>();
  copy_floats(t[0], state.q, "q");
  copy_floats(t[1], state.dq, "dq");
  copy_floats(t[2], state.tau_est, "tauEst");
  copy_floats(t[3], state.quaternion, "quaternion");
  copy_floats(t[4], state.gyroscope, "gyroscope");
  copy_floats(t[5], state.accelerometer, "accelerometer");
  copy_floats(t[6], state.rpy, "rpy");
  const auto foot = t[7].cast<std::vector<int>>();
  for (size_t i = 0; i < 4 && i < foot.size(); ++i) {
    state.foot_force[i] = static_cast<int16_t>(foot[i]);
  }
  state.tick = t[8].cast<uint32_t>();
  const auto remote = t[9].cast<std::string>();
  state.wireless_remote.fill(0);
  for (size_t i = 0; i < state.wireless_remote.size() && i < remote.size(); ++i) {
    state.wireless_remote[i] = static_cast<uint8_t>(remote[i]);
  }
  return true;
}

SendStatus FreeDogClient::send(const MotorCommand & command, double command_at, std::string * reason)
{
  std::vector<double> q(command.q.begin(), command.q.end());
  std::vector<double> kp(command.kp.begin(), command.kp.end());
  std::vector<double> kd(command.kd.begin(), command.kd.end());
  py::tuple result;
  try {
    result = impl_->send_fn(impl_->client, q, kp, kd, command_at).cast<py::tuple>();
  } catch (const py::error_already_set & e) {
    // OSError сокета и прочие непредвиденные ошибки — наверх, узел уйдёт в останов.
    throw std::runtime_error(std::string("send_safe: ") + e.what());
  }
  const int code = result[0].cast<int>();
  if (reason) {
    *reason = result[1].cast<std::string>();
  }
  if (code == 1) {
    return SendStatus::PowerTripped;
  }
  return code == 0 ? SendStatus::Sent : SendStatus::Rejected;
}

void FreeDogClient::request_telemetry()
{
  try {
    impl_->client.attr("request_telemetry")();
  } catch (const py::error_already_set & e) {
    throw std::runtime_error(std::string("request_telemetry: ") + e.what());
  }
}

bool FreeDogClient::tripped()
{
  return impl_->client.attr("tripped").cast<bool>();
}

}  // namespace go1_control
