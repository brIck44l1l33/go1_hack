#include "go1_control/policy_config.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <stdexcept>

namespace go1_control
{

const std::array<const char *, kJoints> kSdkJointNames = {
  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
  "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint"};

const Vec12 kQMin = {-0.863F, -0.686F, -2.818F, -0.863F, -0.686F, -2.818F,
                     -0.863F, -0.686F, -2.818F, -0.863F, -0.686F, -2.818F};
const Vec12 kQMax = {0.863F, 4.501F, -0.888F, 0.863F, 4.501F, -0.888F,
                     0.863F, 4.501F, -0.888F, 0.863F, 4.501F, -0.888F};
const Vec12 kTorqueLimits = {23.7F, 23.7F, 35.55F, 23.7F, 23.7F, 35.55F,
                             23.7F, 23.7F, 35.55F, 23.7F, 23.7F, 35.55F};

namespace
{

[[noreturn]] void fail(const std::string & what)
{
  throw std::runtime_error("deploy.yaml: " + what);
}

std::vector<double> numbers(const YAML::Node & node, size_t size, const std::string & name)
{
  if (!node || !node.IsSequence() || node.size() != size) {
    fail(name + " must contain " + std::to_string(size) + " numbers");
  }
  std::vector<double> out;
  out.reserve(size);
  for (const auto & item : node) {
    out.push_back(item.as<double>());
  }
  return out;
}

std::vector<double> finite(const YAML::Node & node, size_t size, const std::string & name)
{
  auto out = numbers(node, size, name);
  for (double v : out) {
    if (!std::isfinite(v)) {
      fail(name + " must be finite");
    }
  }
  return out;
}

Vec12 vec12(const std::vector<double> & v)
{
  Vec12 out{};
  for (int i = 0; i < kJoints; ++i) {
    out[i] = static_cast<float>(v[i]);
  }
  return out;
}

std::array<int, kJoints> permutation(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsSequence() || node.size() != kJoints) {
    fail(name + " must be a permutation of 0..11");
  }
  std::array<int, kJoints> out{};
  std::array<bool, kJoints> seen{};
  for (int i = 0; i < kJoints; ++i) {
    const int v = node[i].as<int>();
    if (v < 0 || v >= kJoints || seen[v]) {
      fail(name + " must be a permutation of 0..11");
    }
    seen[v] = true;
    out[i] = v;
  }
  return out;
}

const std::vector<std::pair<std::string, int>> kTermDims = {
  {"base_ang_vel", 3}, {"projected_gravity", 3}, {"velocity_commands", 3},
  {"joint_pos_rel", 12}, {"joint_vel_rel", 12}, {"last_action", 12}};

}  // namespace

PolicyConfig PolicyConfig::load(const std::string & path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception & e) {
    fail(std::string("cannot read ") + path + ": " + e.what());
  }
  PolicyConfig cfg;
  cfg.observation_to_sdk = permutation(root["joint_ids_map"], "joint_ids_map");
  cfg.step_dt = root["step_dt"].as<double>();
  if (!std::isfinite(cfg.step_dt) || cfg.step_dt <= 0) {
    fail("step_dt must be positive");
  }
  cfg.kp = vec12(finite(root["stiffness"], kJoints, "stiffness"));
  cfg.kd = vec12(finite(root["damping"], kJoints, "damping"));
  for (int i = 0; i < kJoints; ++i) {
    if (cfg.kp[i] < 0 || cfg.kd[i] < 0) {
      fail("PD gains must be nonnegative");
    }
  }
  // default_joint_pos экспортирован в порядке Isaac.
  const auto default_isaac = finite(root["default_joint_pos"], kJoints, "default_joint_pos");
  for (int i = 0; i < kJoints; ++i) {
    cfg.default_q[cfg.observation_to_sdk[i]] = static_cast<float>(default_isaac[i]);
  }

  const YAML::Node actions = root["actions"];
  if (!actions || !actions.IsMap() || actions.size() != 1 || !actions["JointPositionAction"]) {
    fail("expected exactly one JointPositionAction term");
  }
  const YAML::Node action = actions["JointPositionAction"];
  const YAML::Node names = action["joint_names"];
  if (!names || !names.IsSequence() || names.size() != kJoints) {
    fail("action joint_names must list the 12 Go1 SDK joints");
  }
  std::array<bool, kJoints> seen{};
  for (int i = 0; i < kJoints; ++i) {
    const auto name = names[i].as<std::string>();
    const auto it = std::find(kSdkJointNames.begin(), kSdkJointNames.end(), name);
    if (it == kSdkJointNames.end()) {
      fail("unknown action joint " + name);
    }
    const int sdk = static_cast<int>(it - kSdkJointNames.begin());
    if (seen[sdk]) {
      fail("duplicate action joint " + name);
    }
    seen[sdk] = true;
    cfg.action_to_sdk[i] = sdk;
  }
  if (action["joint_ids"] && !action["joint_ids"].IsNull()) {
    const auto ids = permutation(action["joint_ids"], "action joint_ids");
    for (int i = 0; i < kJoints; ++i) {
      if (cfg.observation_to_sdk[ids[i]] != cfg.action_to_sdk[i]) {
        fail("action joint_ids contradict joint_names/joint_ids_map");
      }
    }
  }
  if (action["clip"] && !action["clip"].IsNull()) {
    fail("only the raw_action_clip action contract is supported");
  }
  cfg.scale = vec12(finite(action["scale"], kJoints, "action scale"));
  cfg.offset = vec12(finite(action["offset"], kJoints, "action offset"));
  for (int i = 0; i < kJoints; ++i) {
    if (std::abs(cfg.offset[i] - cfg.default_q[cfg.action_to_sdk[i]]) > 1e-5F) {
      fail("action offset differs from the default joint pose");
    }
  }
  // Границы сравниваются в double до перевода во float32, как в policy.py.
  const auto lower = finite(action["min_target"], kJoints, "min_target");
  const auto upper = finite(action["max_target"], kJoints, "max_target");
  const double max_delta = action["max_delta_rad"].as<double>();
  if (!(max_delta > 0 && max_delta <= M_PI / 36.0 + 1e-12)) {
    fail("max_delta_rad must be positive and at most 5 degrees");
  }
  double guard = 1e-6;
  if (action["float_guard_rad"]) {
    guard = action["float_guard_rad"].as<double>();
  }
  if (!(guard >= 1e-6 && guard < max_delta)) {
    fail("float_guard_rad must be >= 1e-6 and below max_delta_rad");
  }
  for (int i = 0; i < kJoints; ++i) {
    const int sdk = cfg.action_to_sdk[i];
    if (lower[i] >= upper[i]) {
      fail("min_target must be less than max_target");
    }
    if (lower[i] < static_cast<double>(kQMin[sdk]) - 1e-6 ||
      upper[i] > static_cast<double>(kQMax[sdk]) + 1e-6)
    {
      fail("action bounds exceed the T2 limits");
    }
    cfg.target_lower[i] = static_cast<float>(lower[i]) + static_cast<float>(guard);
    cfg.target_upper[i] = static_cast<float>(upper[i]) - static_cast<float>(guard);
    if (cfg.target_lower[i] >= cfg.target_upper[i]) {
      fail("float_guard_rad leaves no valid target interval");
    }
  }
  cfg.target_step = static_cast<float>(max_delta - guard);
  cfg.raw_clip = static_cast<float>(action["raw_action_clip"].as<double>());
  if (std::isnan(cfg.raw_clip) || cfg.raw_clip <= 0) {
    fail("raw_action_clip must be positive or .inf");
  }
  cfg.check_torques = action["check_torques"] ? action["check_torques"].as<bool>() : false;
  if (action["torque_limits_nm"]) {
    cfg.torque_limits = vec12(finite(action["torque_limits_nm"], kJoints, "torque_limits_nm"));
  } else {
    for (int i = 0; i < kJoints; ++i) {
      cfg.torque_limits[i] = kTorqueLimits[cfg.action_to_sdk[i]];
    }
  }
  for (int i = 0; i < kJoints; ++i) {
    if (cfg.torque_limits[i] <= 0 || cfg.torque_limits[i] > kTorqueLimits[cfg.action_to_sdk[i]] + 1e-5F) {
      fail("torque limits must be positive and within the Go1 limits");
    }
  }
  if (action["collision_check"] && action["collision_check"].as<std::string>() != "none") {
    // MuJoCo-проверка коллизий в C++ не переносится: самоколлизии на роботе
    // закрывает PositionLimit форка. Явно сообщаем, а не молча игнорируем.
    fail("collision_check other than 'none' is not supported by go1_control");
  }

  const YAML::Node ranges = root["commands"]["base_velocity"]["ranges"];
  const char * keys[3] = {"lin_vel_x", "lin_vel_y", "ang_vel_z"};
  for (int k = 0; k < 3; ++k) {
    const auto r = finite(ranges[keys[k]], 2, keys[k]);
    if (r[0] > r[1]) {
      fail(std::string("invalid command range ") + keys[k]);
    }
    cfg.command_ranges[k] = {static_cast<float>(r[0]), static_cast<float>(r[1])};
  }

  const YAML::Node obs = root["observations"];
  if (!obs || !obs.IsMap() || obs.size() != kTermDims.size()) {
    fail("unsupported observation terms");
  }
  size_t index = 0;
  for (const auto & item : obs) {
    const auto name = item.first.as<std::string>();
    if (name != kTermDims[index].first) {
      fail("unsupported observation term/order at " + name);
    }
    const YAML::Node term = item.second;
    const YAML::Node params = term["params"];
    const bool needs_command = name == "velocity_commands";
    const bool params_ok = needs_command ?
      (params && params.IsMap() && params.size() == 1 &&
      params["command_name"] && params["command_name"].as<std::string>() == "base_velocity") :
      (!params || params.IsNull() || (params.IsMap() && params.size() == 0));
    if (!params_ok) {
      fail("unsupported observation params for " + name);
    }
    ObservationTerm t;
    t.name = name;
    t.dim = kTermDims[index].second;
    t.history = term["history_length"].as<int>();
    if (t.history < 1) {
      fail("invalid history_length for " + name);
    }
    for (double v : finite(term["scale"], static_cast<size_t>(t.dim), name + " scale")) {
      t.scale.push_back(static_cast<float>(v));
    }
    if (term["clip"] && !term["clip"].IsNull()) {
      const auto c = finite(term["clip"], 2, name + " clip");
      if (c[0] > c[1]) {
        fail("invalid clip for " + name);
      }
      t.has_clip = true;
      t.clip_low = static_cast<float>(c[0]);
      t.clip_high = static_cast<float>(c[1]);
    }
    cfg.observation_size += t.dim * t.history;
    cfg.terms.push_back(std::move(t));
    ++index;
  }
  return cfg;
}

}  // namespace go1_control
