// go1_control_node: RL-политика на реальном Go1 Pro через форк FreeDog.
//
// Потоки:
//   * основной — rclcpp executor: /teleop/cmd_vel, /cmd_vel (Nav2), сервисы start/stop;
//   * поток управления — интерпретатор Python с форком, цикл io_rate_hz:
//     LowState -> Controller (наблюдения, ONNX, фильтр целей) -> send_safe.
// Всё, что касается форка и Controller, живёт только в потоке управления.

#include <pthread.h>
#include <sched.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/int16_multi_array.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "go1_control/controller.hpp"
#include "go1_control/free_dog_client.hpp"
#include "go1_control/remote.hpp"

namespace go1_control
{

namespace
{

Vec12 gains(const std::vector<double> & value, const Vec12 & fallback, const std::string & name)
{
  // [] -> из deploy.yaml; 3 числа -> hip, thigh, calf для всех лап; 12 чисел -> порядок SDK.
  if (value.empty()) {
    return fallback;
  }
  Vec12 out{};
  if (value.size() == 3) {
    for (int i = 0; i < kJoints; ++i) {out[i] = static_cast<float>(value[i % 3]);}
  } else if (value.size() == kJoints) {
    for (int i = 0; i < kJoints; ++i) {out[i] = static_cast<float>(value[i]);}
  } else {
    throw std::invalid_argument(name + " must have 0, 3 or 12 values");
  }
  for (float v : out) {
    if (!std::isfinite(v) || v < 0) {
      throw std::invalid_argument(name + " must be finite and nonnegative");
    }
  }
  return out;
}

float wrap_angle(float a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

float clampf(float v, float limit)
{
  return std::min(std::max(v, -limit), limit);
}

}  // namespace

class Go1ControlNode : public rclcpp::Node
{
  // Массивы объявляются с dynamic_typing: в YAML допустимы [] и целые числа ([1, 2, 2]).
  std::vector<double> number_array(const std::string & name, const std::vector<double> & def)
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.dynamic_typing = true;
    declare_parameter(name, rclcpp::ParameterValue(def), d);
    const auto p = get_parameter(name);
    switch (p.get_type()) {
      case rclcpp::ParameterType::PARAMETER_NOT_SET: return {};
      case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY: return p.as_double_array();
      case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY: {
          std::vector<double> out;
          for (auto v : p.as_integer_array()) {out.push_back(static_cast<double>(v));}
          return out;
        }
      default: throw std::invalid_argument(name + " must be a list of numbers");
    }
  }

  std::vector<std::string> string_array(const std::string & name, const std::vector<std::string> & def)
  {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.dynamic_typing = true;
    declare_parameter(name, rclcpp::ParameterValue(def), d);
    const auto p = get_parameter(name);
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_NOT_SET) {return {};}
    if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
      throw std::invalid_argument(name + " must be a list of strings");
    }
    return p.as_string_array();
  }

public:
  Go1ControlNode()
  : Node("go1_control")
  {
    settings_.local_ip = declare_parameter("local_ip", settings_.local_ip);
    settings_.local_port = declare_parameter("local_port", settings_.local_port);
    settings_.peer_ip = declare_parameter("peer_ip", settings_.peer_ip);
    settings_.peer_port = declare_parameter("peer_port", settings_.peer_port);
    settings_.state_timeout = declare_parameter("state_timeout", settings_.state_timeout);
    settings_.command_timeout = declare_parameter("command_timeout", settings_.command_timeout);
    settings_.power_factor = declare_parameter("power_factor", settings_.power_factor);

    enable_motion_ = declare_parameter("enable_motion", false);
    request_telemetry_ = declare_parameter("request_telemetry", true);
    autostart_ = declare_parameter("autostart", false);
    io_rate_hz_ = declare_parameter("io_rate_hz", 200.0);
    publish_rate_hz_ = declare_parameter("publish_rate_hz", 50.0);
    telemetry_lost_s_ = declare_parameter("telemetry_lost_s", 0.1);
    rt_priority_ = declare_parameter("rt_priority", 0);
    cpu_core_ = declare_parameter("cpu_core", -1);

    const auto deploy = declare_parameter("deploy_config", std::string());
    const auto model = declare_parameter("policy_path", std::string());
    if (deploy.empty() || model.empty()) {
      throw std::invalid_argument("deploy_config and policy_path are required");
    }
    config_ = PolicyConfig::load(deploy);

    ControllerOptions options;
    options.stand_duration = declare_parameter("stand_duration", 3.0);
    options.settle_duration = declare_parameter("settle_duration", 1.0);
    options.run_kp = gains(number_array("kp", {}), config_.kp, "kp");
    options.run_kd = gains(number_array("kd", {}), config_.kd, "kd");
    options.stand_kp = gains(number_array("stand_kp", {}), options.run_kp,
        "stand_kp");
    options.stand_kd = gains(number_array("stand_kd", {}), options.run_kd,
        "stand_kd");
    options.damp_kd = gains(number_array("damp_kd", {2.0, 2.0, 2.0}), {},
        "damp_kd");
    controller_ = std::make_unique<Controller>(config_, make_onnx_policy(model,
        config_.observation_size), options);

    cmd_timeout_s_ = declare_parameter("cmd_timeout", 0.5);
    // Два источника скоростей, оба Twist:
    //   teleop_cmd_topic (/teleop/cmd_vel) — телеуправление оператора (ручной режим);
    //   nav_cmd_topic    (/cmd_vel)        — Nav2 controller_server (режим навигации).
    // nav_enabled=true: политика берёт скорости Nav2, но только пока оператор жив —
    // телеуправление продолжает слать нули в teleop_cmd_topic («пульс»). Обрыв SSH или
    // выход из телеуправления -> через cmd_timeout команда 0. В ручном режиме /cmd_vel
    // (Nav2) полностью игнорируется, поэтому «пробел» в телеуправлении всегда останавливает.
    teleop_topic_ = declare_parameter("teleop_cmd_topic", std::string("/teleop/cmd_vel"));
    nav_topic_ = declare_parameter("nav_cmd_topic", std::string("/cmd_vel"));
    if (teleop_topic_ == nav_topic_) {
      throw std::invalid_argument("teleop_cmd_topic and nav_cmd_topic must differ");
    }
    nav_enabled_ = declare_parameter("nav_enabled", false);
    max_vx_ = static_cast<float>(declare_parameter("max_vx", 0.6));
    max_vy_ = static_cast<float>(declare_parameter("max_vy", 0.05));
    max_wz_ = static_cast<float>(declare_parameter("max_wz", 0.8));
    command_source_ = declare_parameter("command_source", std::string("topic"));
    if (command_source_ != "topic" && command_source_ != "remote") {
      throw std::invalid_argument("command_source must be 'topic' or 'remote'");
    }
    stick_deadzone_ = static_cast<float>(declare_parameter("stick_deadzone", 0.08));
    estop_mask_ = button_mask(string_array("remote_stop_buttons", {"L2", "B"}));
    start_mask_ = button_mask(string_array("remote_start_buttons", {"L1", "A"}));

    yaw_hold_ = declare_parameter("yaw_hold.enabled", false);
    stand_only_ = declare_parameter("stand_only", false);
    yaw_kp_ = static_cast<float>(declare_parameter("yaw_hold.kp", 1.5));
    yaw_max_wz_ = static_cast<float>(declare_parameter("yaw_hold.max_wz", 0.3));
    wz_trim_ = static_cast<float>(declare_parameter("wz_trim", 0.0));

    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    foot_pub_ = create_publisher<std_msgs::msg::Int16MultiArray>("~/foot_force", 10);
    target_pub_ = create_publisher<sensor_msgs::msg::JointState>("~/target", 10);
    phase_pub_ = create_publisher<std_msgs::msg::String>("~/phase", rclcpp::QoS(1).transient_local());
    stats_pub_ = create_publisher<std_msgs::msg::String>("~/stats", 10);
    cmd_applied_pub_ = create_publisher<geometry_msgs::msg::Twist>("~/cmd_applied", 10);

    // Меняются на ходу: ros2 param set /go1_control stand_only false
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "stand_only") {
            stand_only_ = p.as_bool();
          } else if (p.get_name() == "yaw_hold.enabled") {
            yaw_hold_ = p.as_bool();
          } else if (p.get_name() == "yaw_hold.kp") {
            const double v = p.as_double();
            if (!std::isfinite(v) || v < 0.0 || v > 5.0) {
              result.successful = false;
              result.reason = "yaw_hold.kp must be within [0, 5]";
            } else {
              yaw_kp_ = static_cast<float>(v);
            }
          } else if (p.get_name() == "nav_enabled") {
            nav_enabled_ = p.as_bool();
            RCLCPP_WARN(get_logger(), "command source: %s",
              nav_enabled_.load() ? ("navigation " + nav_topic_).c_str() : ("teleop " + teleop_topic_).c_str());
          } else if (p.get_name() == "wz_trim") {
            const double v = p.as_double();
            if (!std::isfinite(v) || std::abs(v) > 0.2) {
              result.successful = false;
              result.reason = "wz_trim must be within [-0.2, 0.2] rad/s";
            } else {
              wz_trim_ = static_cast<float>(v);
            }
          }
        }
        return result;
      });

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      teleop_topic_, 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        cmd_ = {static_cast<float>(msg->linear.x), static_cast<float>(msg->linear.y),
          static_cast<float>(msg->angular.z)};
        cmd_stamp_ = monotonic_now();
      });
    nav_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      nav_topic_, 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(cmd_mutex_);
        nav_cmd_ = {static_cast<float>(msg->linear.x), static_cast<float>(msg->linear.y),
          static_cast<float>(msg->angular.z)};
        nav_stamp_ = monotonic_now();
      });
    start_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/start", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr res) {
        start_requested_ = true;
        res->success = true;
        res->message = enable_motion_ ? "start requested" : "start requested (dry run, enable_motion=false)";
      });
    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/stop", [this](std_srvs::srv::Trigger::Request::ConstSharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr res) {
        stop_requested_ = true;
        res->success = true;
        res->message = "stop (damping) requested";
      });

    RCLCPP_WARN(get_logger(), "enable_motion=%s; policy obs=%d; io %.0f Hz; kp[0..2]=%.2f %.2f %.2f kd[0..2]=%.2f %.2f %.2f",
      enable_motion_ ? "TRUE" : "false (dry run)", config_.observation_size, io_rate_hz_,
      options.run_kp[0], options.run_kp[1], options.run_kp[2],
      options.run_kd[0], options.run_kd[1], options.run_kd[2]);
    running_ = true;
    worker_ = std::thread([this] {control_thread();});
  }

  ~Go1ControlNode() override
  {
    running_ = false;
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  void configure_thread()
  {
    if (rt_priority_ > 0) {
      sched_param sp{};
      sp.sched_priority = rt_priority_;
      if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) {
        RCLCPP_WARN(get_logger(), "SCHED_FIFO %d not permitted; running with normal priority",
          rt_priority_);
      }
    }
    if (cpu_core_ >= 0) {
      cpu_set_t set;
      CPU_ZERO(&set);
      CPU_SET(cpu_core_, &set);
      if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) {
        RCLCPP_WARN(get_logger(), "cannot pin control thread to CPU %d", cpu_core_);
      }
    }
  }

  void publish_phase(Phase phase)
  {
    std_msgs::msg::String msg;
    msg.data = to_string(phase);
    if (rclcpp::ok()) {
      phase_pub_->publish(msg);
    }
    RCLCPP_INFO(get_logger(), "phase -> %s", msg.data.c_str());
  }

  Vec3 current_command(double now, const RobotState & state)
  {
    Vec3 cmd{};
    if (command_source_ == "remote") {
      const auto r = parse_remote(state.wireless_remote);
      auto dz = [this](float v) {return std::abs(v) < stick_deadzone_ ? 0.F : v;};
      cmd = {dz(r.ly) * max_vx_, -dz(r.lx) * max_vy_, -dz(r.rx) * max_wz_};
    } else {
      std::lock_guard<std::mutex> lock(cmd_mutex_);
      const bool operator_alive = cmd_stamp_ > 0 && now - cmd_stamp_ <= cmd_timeout_s_;
      if (nav_enabled_) {
        if (operator_alive && nav_stamp_ > 0 && now - nav_stamp_ <= cmd_timeout_s_) {
          cmd = nav_cmd_;
        }
      } else if (operator_alive) {
        cmd = cmd_;
      }
    }
    cmd = {clampf(cmd[0], max_vx_), clampf(cmd[1], max_vy_), clampf(cmd[2], max_wz_)};

    // Стабилизация курса (разрешена ТЗ): при нулевой угловой команде держим yaw,
    // зафиксированный в момент начала движения, по рысканью IMU.
    const bool moving = std::abs(cmd[0]) > 0.02F || std::abs(cmd[1]) > 0.02F;
    // Под навигацией курс держит сам Nav2 (по лидару): своё удержание не вмешивается.
    const bool hold = yaw_hold_ && !nav_enabled_ && moving && std::abs(cmd[2]) < 1e-3F;
    if (hold) {
      if (!yaw_locked_) {
        yaw_ref_ = state.rpy[2];
        yaw_locked_ = true;
      }
      cmd[2] = clampf(yaw_kp_.load() * wrap_angle(yaw_ref_ - state.rpy[2]), yaw_max_wz_);
    } else {
      yaw_locked_ = false;
    }
    // Подстройка рыскания при ходьбе вперёд (конкретный экземпляр собаки уводит в сторону).
    // Постоянная добавка к wz, пока vx > 0.02; с удержанием курса — как прямая связь
    // к P-регулятору (убирает его статическую ошибку). Разворот на месте не трогает.
    if (cmd[0] > 0.02F) {
      cmd[2] = clampf(cmd[2] + wz_trim_.load(), max_wz_);
    }
    return cmd;
  }

  void publish_state(const RobotState & s, const std::optional<MotorCommand> & target)
  {
    const auto stamp = now();
    sensor_msgs::msg::JointState js;
    js.header.stamp = stamp;
    js.name.assign(kSdkJointNames.begin(), kSdkJointNames.end());
    js.position.assign(s.q.begin(), s.q.end());
    js.velocity.assign(s.dq.begin(), s.dq.end());
    js.effort.assign(s.tau_est.begin(), s.tau_est.end());
    joint_pub_->publish(js);

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = stamp;
    imu.header.frame_id = "trunk";
    imu.orientation.w = s.quaternion[0];
    imu.orientation.x = s.quaternion[1];
    imu.orientation.y = s.quaternion[2];
    imu.orientation.z = s.quaternion[3];
    imu.angular_velocity.x = s.gyroscope[0];
    imu.angular_velocity.y = s.gyroscope[1];
    imu.angular_velocity.z = s.gyroscope[2];
    imu.linear_acceleration.x = s.accelerometer[0];
    imu.linear_acceleration.y = s.accelerometer[1];
    imu.linear_acceleration.z = s.accelerometer[2];
    imu_pub_->publish(imu);

    std_msgs::msg::Int16MultiArray foot;
    foot.data.assign(s.foot_force.begin(), s.foot_force.end());
    foot_pub_->publish(foot);

    if (target) {
      sensor_msgs::msg::JointState t;
      t.header.stamp = stamp;
      t.name = js.name;
      t.position.assign(target->q.begin(), target->q.end());
      t.velocity.assign(target->kp.begin(), target->kp.end());  // kp
      t.effort.assign(target->kd.begin(), target->kd.end());    // kd
      target_pub_->publish(t);
    }
  }

  void control_thread()
  {
    configure_thread();
    std::unique_ptr<FreeDogClient> client;
    try {
      client = std::make_unique<FreeDogClient>(settings_);
      if (request_telemetry_ && !enable_motion_) {
        RCLCPP_WARN(get_logger(),
          "dry run: start packet is not sent, the MCU may stay silent (no telemetry). "
          "Use enable_motion:=true to read sensors (the node stays idle until start).");
      }
    } catch (const std::exception & e) {
      RCLCPP_FATAL(get_logger(), "cannot open FreeDog client: %s", e.what());
      rclcpp::shutdown();
      return;
    }

    const auto period = std::chrono::duration<double>(1.0 / io_rate_hz_);
    auto next = std::chrono::steady_clock::now();
    double last_state_at = -1;
    double last_publish = -1;
    double last_report = monotonic_now();
    double last_stats = -1;
    Phase reported = Phase::Idle;
    publish_phase(reported);
    RobotState state;
    bool have_state = false;
    uint16_t prev_buttons = 0;
    uint64_t sends = 0, rejects = 0, missing = 0, overruns = 0;
    double max_work = 0, sum_work = 0;
    uint64_t loops = 0;
    std::string last_reject;
    bool tripped = false;
    // Стартовый пакет mode=0: MCU молчит, пока не получит первый кадр. Повторяем раз в
    // секунду, пока нет телеметрии и узел ничего не отправляет (Idle/Damping), поэтому
    // порядок «пульт -> контейнер» не важен. Во время стойки/политики не шлём никогда.
    double last_request = -1;
    uint64_t requests = 0;
    bool telemetry_ok = false;
    double sum_read = 0, sum_ctrl = 0, sum_send = 0, max_read = 0, max_send = 0;
    double shutdown_deadline = -1;

    while (true) {
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
      const double t0 = monotonic_now();
      double t_read = 0, t_ctrl = 0, t_send = 0;
      try {
        if (client->read(state)) {
          have_state = true;
          last_state_at = t0;
        } else {
          ++missing;
        }
        t_read = monotonic_now() - t0;
        const bool fresh = have_state && t0 - last_state_at <= settings_.state_timeout;
        // Для сообщений и стартового пакета: «есть телеметрия» = кадр не старше telemetry_lost_s
        // (одиночный пропущенный кадр при перегрузе цикла не считается потерей).
        const bool alive = have_state && t0 - last_state_at <= telemetry_lost_s_;
        if (alive != telemetry_ok) {
          telemetry_ok = alive;
          if (alive) {
            RCLCPP_INFO(get_logger(), "telemetry OK (LowState from MCU)");
          } else {
            RCLCPP_WARN(get_logger(), "telemetry stale: last LowState %.3f s ago (loop %.1f ms)",
              have_state ? t0 - last_state_at : -1.0, (monotonic_now() - t0) * 1e3);
          }
        }
        const Phase now_phase = controller_->phase();
        if (request_telemetry_ && enable_motion_ && !tripped && !alive &&
          (now_phase == Phase::Idle || now_phase == Phase::Damping) &&
          (last_request < 0 || t0 - last_request >= 1.0))
        {
          last_request = t0;
          ++requests;
          if (requests == 1 || requests % 10 == 0) {
            RCLCPP_WARN(get_logger(), "sending explicit start packet (mode=0), attempt %lu%s", requests,
              requests > 1 ? " - is the robot in low-level mode (L2+A, L2+A, L2+B, L1+L2+START)?" : "");
          }
          client->request_telemetry();
        }

        // Завершение узла: 0.5 с демпфирования, затем выход.
        if ((!running_ || !rclcpp::ok()) && shutdown_deadline < 0) {
          shutdown_deadline = t0 + 0.5;
          controller_->stop(t0);
        }
        if (shutdown_deadline >= 0 && (t0 > shutdown_deadline || controller_->phase() == Phase::Idle)) {
          break;
        }

        // Пульт: стоп/старт по фронту нажатия комбинации.
        if (fresh) {
          const uint16_t buttons = parse_remote(state.wireless_remote).buttons;
          if (combo_pressed(buttons, estop_mask_) && !combo_pressed(prev_buttons, estop_mask_)) {
            stop_requested_ = true;
            RCLCPP_WARN(get_logger(), "remote stop pressed");
          }
          if (combo_pressed(buttons, start_mask_) && !combo_pressed(prev_buttons, start_mask_)) {
            start_requested_ = true;
          }
          prev_buttons = buttons;
        }

        if (stop_requested_.exchange(false)) {
          controller_->stop(t0);
        }
        if ((start_requested_.exchange(false) || (autostart_ && reported == Phase::Idle && fresh &&
          sends == 0)) && !tripped && shutdown_deadline < 0)
        {
          std::string why;
          if (!fresh) {
            RCLCPP_ERROR(get_logger(), "start refused: no fresh telemetry");
          } else if (!controller_->start(t0, state, &why)) {
            RCLCPP_ERROR(get_logger(), "start refused: %s", why.c_str());
          }
        }

        // Потеря телеметрии во время движения -> демпфирование (отправить его
        // всё равно можно будет только после возврата свежих кадров).
        const Phase phase = controller_->phase();
        if ((phase == Phase::Standing || phase == Phase::Policy) &&
          (!have_state || t0 - last_state_at > telemetry_lost_s_))
        {
          RCLCPP_ERROR(get_logger(),
            "telemetry lost for %.3f s in %s -> damping. Usual causes: CPU overload (see loop "
            "mean/overruns), robot left low-level mode, network.", t0 - last_state_at,
            to_string(phase));
          controller_->stop(t0);
        }

        controller_->set_stand_only(stand_only_.load());
        std::optional<MotorCommand> target;
        Vec3 applied{};
        const double t_c0 = monotonic_now();
        if (fresh) {
          applied = current_command(t0, state);
          target = controller_->update(t0, state, applied);
        }
        t_ctrl = monotonic_now() - t_c0;
        const double t_s0 = monotonic_now();
        if (target && enable_motion_ && !tripped) {
          std::string reason;
          const auto status = client->send(*target, controller_->target_time(), &reason);
          if (status == SendStatus::Sent) {
            ++sends;
          } else if (status == SendStatus::Rejected) {
            ++rejects;
            last_reject = reason;
          } else {
            tripped = true;
            controller_->idle();
            RCLCPP_FATAL(get_logger(),
              "Unitree PowerProtect tripped: drives set to mode 0, session latched. "
              "Restart the node after checking the robot.");
          }
        }
        t_send = monotonic_now() - t_s0;

        if (controller_->phase() != reported) {
          reported = controller_->phase();
          publish_phase(reported);
        }
        if (fresh && rclcpp::ok() && t0 - last_publish >= 1.0 / publish_rate_hz_) {
          last_publish = t0;
          publish_state(state, target);
          geometry_msgs::msg::Twist tw;
          if (controller_->phase() == Phase::Policy) {
            tw.linear.x = applied[0];
            tw.linear.y = applied[1];
            tw.angular.z = applied[2];
          }
          cmd_applied_pub_->publish(tw);
        }
      } catch (const std::exception & e) {
        // Ошибка политики/наблюдений -> демпфирование; ошибка форка/сокета -> тоже.
        RCLCPP_ERROR(get_logger(), "control error: %s -> damping", e.what());
        controller_->stop(monotonic_now());
      }

      const double work = monotonic_now() - t0;
      max_work = std::max(max_work, work);
      sum_work += work;
      sum_read += t_read;
      sum_ctrl += t_ctrl;
      sum_send += t_send;
      max_read = std::max(max_read, t_read);
      max_send = std::max(max_send, t_send);
      ++loops;
      if (t0 - last_stats >= 0.5 && rclcpp::ok()) {
        last_stats = t0;
        const auto & st = controller_->stats();
        std_msgs::msg::String m;
        m.data = "{\"phase\": \"" + std::string(to_string(controller_->phase())) +
          "\", \"enable_motion\": " + (enable_motion_ ? "true" : "false") +
          ", \"stand_only\": " + (stand_only_.load() ? "true" : "false") +
          ", \"yaw_hold\": " + (yaw_hold_.load() ? "true" : "false") +
          ", \"wz_trim\": " + std::to_string(wz_trim_.load()) +
          ", \"yaw_kp\": " + std::to_string(yaw_kp_.load()) +
          ", \"nav_enabled\": " + (nav_enabled_.load() ? "true" : "false") +
          ", \"tripped\": " + (tripped ? "true" : "false") +
          ", \"sent\": " + std::to_string(sends) + ", \"rejects\": " + std::to_string(rejects) +
          ", \"last_reject\": \"" + last_reject + "\"" +
          ", \"no_state\": " + std::to_string(missing) +
          ", \"inferences\": " + std::to_string(st.inferences) +
          ", \"torque_rejects\": " + std::to_string(st.torque_rejects) +
          ", \"step_clips\": " + std::to_string(st.step_clips) +
          ", \"torque_clamps\": " + std::to_string(st.torque_clamps) +
          ", \"telemetry\": " + (telemetry_ok ? "true" : "false") +
          ", \"overruns\": " + std::to_string(overruns) + "}";
        stats_pub_->publish(m);
      }
      if (t0 - last_report >= 2.0) {
        const auto & st = controller_->stats();
        const double n = loops ? static_cast<double>(loops) : 1.0;
        RCLCPP_INFO(get_logger(),
          "%s | sent %lu rej %lu (%s) no-state %lu | infer %lu torque-rej %lu clamp %lu step-clip %lu | "
          "loop mean %.2f / max %.2f ms (read %.2f/%.2f, ctrl %.2f, send %.2f/%.2f), "
          "budget %.1f ms, overruns %lu",
          to_string(controller_->phase()), sends, rejects, last_reject.c_str(), missing,
          st.inferences, st.torque_rejects, st.torque_clamps, st.step_clips,
          sum_work / n * 1e3, max_work * 1e3, sum_read / n * 1e3, max_read * 1e3,
          sum_ctrl / n * 1e3, sum_send / n * 1e3, max_send * 1e3, 1e3 / io_rate_hz_, overruns);
        if (sum_work / n > 0.7 / io_rate_hz_) {
          RCLCPP_WARN(get_logger(),
            "control loop uses %.0f%% of its %.1f ms budget: commands become irregular. "
            "Stop other CPU load (docker stats) or lower io_rate_hz.",
            100.0 * sum_work / n * io_rate_hz_, 1e3 / io_rate_hz_);
        }
        max_work = 0;
        sum_work = 0;
        sum_read = sum_ctrl = sum_send = max_read = max_send = 0;
        loops = 0;
        last_report = t0;
      }
      if (std::chrono::steady_clock::now() > next) {
        ++overruns;
        next = std::chrono::steady_clock::now();
      }
      std::this_thread::sleep_until(next);
    }
    client.reset();  // закрыть сокет и интерпретатор в этом же потоке
  }

  FreeDogSettings settings_;
  PolicyConfig config_;
  std::unique_ptr<Controller> controller_;
  bool enable_motion_ = false;
  bool request_telemetry_ = false;
  bool autostart_ = false;
  double io_rate_hz_ = 200;
  double publish_rate_hz_ = 50;
  double telemetry_lost_s_ = 0.1;
  int rt_priority_ = 0;
  int cpu_core_ = -1;

  double cmd_timeout_s_ = 0.5;
  float max_vx_ = 0.6F, max_vy_ = 0.05F, max_wz_ = 0.8F;
  std::string command_source_;
  float stick_deadzone_ = 0.08F;
  uint16_t estop_mask_ = 0, start_mask_ = 0;
  std::atomic<bool> yaw_hold_{false}, stand_only_{false};
  bool yaw_locked_ = false;
  std::atomic<float> yaw_kp_{1.5F};
  float yaw_max_wz_ = 0.3F, yaw_ref_ = 0.F;
  std::atomic<float> wz_trim_{0.F};

  std::mutex cmd_mutex_;
  Vec3 cmd_{};
  double cmd_stamp_ = -1;
  Vec3 nav_cmd_{};
  double nav_stamp_ = -1;
  std::string nav_topic_, teleop_topic_;
  std::atomic<bool> nav_enabled_{false};
  std::atomic<bool> start_requested_{false};
  std::atomic<bool> stop_requested_{false};
  std::atomic<bool> running_{false};
  std::thread worker_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_, target_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Int16MultiArray>::SharedPtr foot_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr phase_pub_, stats_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_applied_pub_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_, nav_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_, stop_srv_;
};

}  // namespace go1_control

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    auto node = std::make_shared<go1_control::Go1ControlNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("go1_control"), "%s", e.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
