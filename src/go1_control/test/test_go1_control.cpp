#include <gtest/gtest.h>

#include <cmath>
#include <string>

#include "go1_control/controller.hpp"
#include "go1_control/remote.hpp"

using namespace go1_control;

namespace
{

const std::string kModels = GO1_MODELS_DIR;

RobotState lying()
{
  RobotState s;
  for (int i = 0; i < kJoints; ++i) {
    s.q[i] = (i % 3 == 0) ? 0.F : (i % 3 == 1 ? 1.1F : -2.6F);
  }
  return s;
}

ControllerOptions options(const PolicyConfig & cfg)
{
  ControllerOptions o;
  o.stand_duration = 1.0;
  o.settle_duration = 0.5;
  o.stand_kp = o.run_kp = cfg.kp;
  o.stand_kd = o.run_kd = cfg.kd;
  o.damp_kd.fill(2.F);
  return o;
}

}  // namespace

TEST(PolicyConfig, LoadsDeployYaml)
{
  const auto cfg = PolicyConfig::load(kModels + "/deploy.yaml");
  EXPECT_EQ(cfg.observation_size, 225);
  EXPECT_NEAR(cfg.step_dt, 0.02, 1e-9);
  EXPECT_FLOAT_EQ(cfg.default_q[1], 0.85F);   // FR_thigh в порядке SDK
  EXPECT_FLOAT_EQ(cfg.default_q[3], 0.1F);    // FL_hip
  EXPECT_EQ(cfg.observation_to_sdk[1], 3);    // Isaac FL_hip -> SDK 3
  EXPECT_TRUE(std::isinf(cfg.raw_clip));
}

TEST(Policy, ProjectedGravityUpright)
{
  const auto g = projected_gravity({1.F, 0.F, 0.F, 0.F});
  EXPECT_NEAR(g[0], 0.F, 1e-6);
  EXPECT_NEAR(g[1], 0.F, 1e-6);
  EXPECT_NEAR(g[2], -1.F, 1e-6);
}

TEST(Controller, IdleSendsNothingAndStandReachesDefault)
{
  const auto cfg = PolicyConfig::load(kModels + "/deploy.yaml");
  Controller c(cfg, make_onnx_policy(kModels + "/policy.onnx", cfg.observation_size), options(cfg));
  RobotState s = lying();
  EXPECT_FALSE(c.update(0.0, s, {}).has_value());
  ASSERT_TRUE(c.start(0.0, s, nullptr));
  Vec12 previous = s.q;
  for (int k = 0; k <= 280; ++k) {  // 1.4 с при 200 Гц
    const double t = k * 0.005;
    const auto cmd = c.update(t, s, {});
    ASSERT_TRUE(cmd.has_value());
    for (int i = 0; i < kJoints; ++i) {
      EXPECT_LE(std::abs(cmd->q[i] - previous[i]), cfg.target_step + 1e-6F);
    }
    previous = cmd->q;
    s.q = cmd->q;  // идеальное слежение
  }
  EXPECT_EQ(c.phase(), Phase::Standing);
  for (int i = 0; i < kJoints; ++i) {
    EXPECT_NEAR(previous[i], cfg.default_q[i], 1e-4);
  }
}

TEST(Controller, PolicyRunsAt50HzThenDamps)
{
  const auto cfg = PolicyConfig::load(kModels + "/deploy.yaml");
  Controller c(cfg, make_onnx_policy(kModels + "/policy.onnx", cfg.observation_size), options(cfg));
  RobotState s = lying();
  s.q = cfg.default_q;
  ASSERT_TRUE(c.start(0.0, s, nullptr));
  for (int k = 0; k < 400; ++k) {  // 2 с при 200 Гц
    const auto cmd = c.update(k * 0.005, s, {0.3F, 0.F, 0.F});
    s.q = cmd->q;
  }
  EXPECT_EQ(c.phase(), Phase::Policy);
  EXPECT_NEAR(static_cast<double>(c.stats().inferences), 25.0, 2.0);  // 0.5 с политики
  c.stop(2.0);
  const auto damp = c.update(2.005, s, {});
  ASSERT_TRUE(damp.has_value());
  for (int i = 0; i < kJoints; ++i) {
    EXPECT_EQ(damp->kp[i], 0.F);
    EXPECT_EQ(damp->kd[i], 2.F);
  }
}

TEST(Controller, StandOnlyHoldsPoseThenReleasesPolicy)
{
  const auto cfg = PolicyConfig::load(kModels + "/deploy.yaml");
  Controller c(cfg, make_onnx_policy(kModels + "/policy.onnx", cfg.observation_size), options(cfg));
  RobotState s = lying();
  c.set_stand_only(true);
  ASSERT_TRUE(c.start(0.0, s, nullptr));
  double t = 0;
  for (int k = 0; k < 2000; ++k, t += 0.005) {  // 10 с: дольше подъёма и выдержки
    s.q = c.update(t, s, {0.3F, 0.F, 0.5F})->q;
  }
  EXPECT_EQ(c.phase(), Phase::Standing);
  EXPECT_EQ(c.stats().inferences, 0u);
  for (int i = 0; i < kJoints; ++i) {
    EXPECT_NEAR(s.q[i], cfg.default_q[i], 1e-5);
  }
  c.set_stand_only(false);
  for (int k = 0; k < 100; ++k, t += 0.005) {
    s.q = c.update(t, s, {0.3F, 0.F, 0.F})->q;
  }
  EXPECT_EQ(c.phase(), Phase::Policy);
  EXPECT_NEAR(static_cast<double>(c.stats().inferences), 25.0, 2.0);
  c.set_stand_only(true);  // обратно в стойку во время политики
  for (int k = 0; k < 400; ++k, t += 0.005) {
    s.q = c.update(t, s, {0.3F, 0.F, 0.F})->q;
  }
  EXPECT_EQ(c.phase(), Phase::Standing);
  for (int i = 0; i < kJoints; ++i) {
    EXPECT_NEAR(s.q[i], cfg.default_q[i], 1e-5);
  }
}

TEST(Controller, StandUnderLoadClampsTorqueInsteadOfFreezing)
{
  // Лапы под весом не успевают за целью (здесь — совсем не двигаются).
  // Раньше вся цель отбрасывалась, и подъём «замерзал»; теперь цель каждого сустава
  // поджимается к пределу момента и продолжает тянуть.
  const auto cfg = PolicyConfig::load(kModels + "/deploy.yaml");
  ASSERT_TRUE(cfg.check_torques);
  auto o = options(cfg);
  o.stand_kp.fill(60.F);
  o.stand_kd.fill(2.F);
  Controller c(cfg, make_onnx_policy(kModels + "/policy.onnx", cfg.observation_size), o);
  const RobotState s = lying();
  c.set_stand_only(true);
  ASSERT_TRUE(c.start(0.0, s, nullptr));
  double t = 0;
  MotorCommand cmd;
  for (int k = 0; k < 400; ++k, t += 0.005) {
    cmd = *c.update(t, s, {0.F, 0.F, 0.F});
    for (int i = 0; i < kJoints; ++i) {
      const float tau = cmd.kp[i] * (cmd.q[i] - s.q[i]) - cmd.kd[i] * s.dq[i];
      EXPECT_LE(std::abs(tau), (i % 3 == 2 ? 35.55F : 23.7F) + 1e-3F) << "joint " << i;
    }
  }
  EXPECT_EQ(c.stats().torque_rejects, 0u);
  EXPECT_GT(c.stats().torque_clamps, 0u);
  // Колено тянет к стойке на пределе момента: цель сдвинута от лёжа к -1.7.
  EXPECT_NEAR(cmd.q[2], s.q[2] + 35.55F / 60.F, 1e-3);
  EXPECT_GT(cmd.q[2], s.q[2] + 0.5F);
}

TEST(Controller, RefusesStartOutsideLimits)
{
  const auto cfg = PolicyConfig::load(kModels + "/deploy.yaml");
  Controller c(cfg, make_onnx_policy(kModels + "/policy.onnx", cfg.observation_size), options(cfg));
  RobotState s = lying();
  s.q[2] = 0.5F;  // колено вне диапазона
  std::string why;
  EXPECT_FALSE(c.start(0.0, s, &why));
  EXPECT_NE(why.find("FR_calf"), std::string::npos);
}

TEST(Remote, ParsesButtons)
{
  std::array<uint8_t, 40> raw{};
  raw[2] = 1 << 5;  // L2
  raw[3] = 1 << 1;  // B (бит 9)
  const auto r = parse_remote(raw);
  EXPECT_TRUE(combo_pressed(r.buttons, button_mask({"L2", "B"})));
  EXPECT_FALSE(combo_pressed(r.buttons, button_mask({"L1", "A"})));
  EXPECT_THROW(button_mask({"Z"}), std::invalid_argument);
}
