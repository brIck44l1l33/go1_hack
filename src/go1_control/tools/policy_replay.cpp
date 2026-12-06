// Офлайн-прогон Controller без робота и без ROS.
//
//   go1_policy_replay deploy.yaml policy.onnx stand_s settle_s < input.csv > output.csv
//
// Вход (CSV, без заголовка): t, q[12], dq[12], quat_wxyz[4], gyro[3], cmd[3]
// Выход: t, phase, target_q[12], last_action[12]
// Используется tools/policy_parity.py для сверки с go1_rl_controller (Python).
#include <cstdio>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include "go1_control/controller.hpp"

using namespace go1_control;

int main(int argc, char ** argv)
{
  if (argc != 5) {
    std::cerr << "usage: go1_policy_replay deploy.yaml policy.onnx stand_s settle_s < in.csv\n";
    return 2;
  }
  try {
    const PolicyConfig cfg = PolicyConfig::load(argv[1]);
    ControllerOptions opt;
    opt.stand_duration = std::stod(argv[3]);
    opt.settle_duration = std::stod(argv[4]);
    opt.stand_kp = opt.run_kp = cfg.kp;
    opt.stand_kd = opt.run_kd = cfg.kd;
    Controller controller(cfg, make_onnx_policy(argv[2], cfg.observation_size), opt);
    std::string line;
    bool started = false;
    while (std::getline(std::cin, line)) {
      if (line.empty()) {continue;}
      std::stringstream ss(line);
      std::vector<double> v;
      std::string cell;
      while (std::getline(ss, cell, ',')) {v.push_back(std::stod(cell));}
      if (v.size() != 1 + 12 + 12 + 4 + 3 + 3) {
        std::cerr << "bad row with " << v.size() << " values\n";
        return 2;
      }
      RobotState s;
      size_t k = 1;
      for (int i = 0; i < 12; ++i) {s.q[i] = static_cast<float>(v[k++]);}
      for (int i = 0; i < 12; ++i) {s.dq[i] = static_cast<float>(v[k++]);}
      for (int i = 0; i < 4; ++i) {s.quaternion[i] = static_cast<float>(v[k++]);}
      for (int i = 0; i < 3; ++i) {s.gyroscope[i] = static_cast<float>(v[k++]);}
      Vec3 cmd{};
      for (int i = 0; i < 3; ++i) {cmd[i] = static_cast<float>(v[k++]);}
      if (!started) {
        std::string why;
        if (!controller.start(v[0], s, &why)) {
          std::cerr << "start refused: " << why << "\n";
          return 1;
        }
        started = true;
      }
      const auto out = controller.update(v[0], s, cmd);
      std::printf("%.9f,%s", v[0], to_string(controller.phase()));
      for (int i = 0; i < 12; ++i) {std::printf(",%.9g", out->q[i]);}
      for (int i = 0; i < 12; ++i) {std::printf(",%.9g", controller.last_action()[i]);}
      std::printf("\n");
    }
  } catch (const std::exception & e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
