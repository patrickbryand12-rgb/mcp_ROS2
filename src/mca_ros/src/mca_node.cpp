// mca_node - the motion cueing algorithm as a ROS 2 node.
//
//   /mca/input (mca_msgs/MotionInput)  --->  Mca::step() every T  --->  /mca/platform_cmd (Vector3)
//
// The node does not know where the input comes from. An adapter (CARLA, a recording, a real
// IMU) converts its data to mca_msgs/MotionInput and publishes it on the input topic.
//
// Cycle logic (same as the SCANeR loop of Motion Interface 1.9):
//   every T seconds one cycle runs. If a NEW input message arrived since the last cycle the
//   sample is valid, otherwise the algorithm runs on its previous values ("no new data").
//
// Only the API that both branches of mca_core share is used here (Params, load_legacy_config,
// Mca::step), so the node builds against mca_modular and mca_modular_fixed alike.
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/vector3.hpp"
#include "mca/config.h"
#include "mca/mca.h"
#include "mca_msgs/msg/motion_input.hpp"
#include "rclcpp/rclcpp.hpp"

class McaNode : public rclcpp::Node {
public:
  McaNode() : Node("mca_node") {
    // ---- parameters ------------------------------------------------------------------
    const std::string config_file = declare_parameter<std::string>("config_file", "");
    const bool legacy_numbers = declare_parameter<bool>("legacy_numbers", false);
    const double time_step = declare_parameter<double>("time_step", 0.02);
    const std::string input_topic = declare_parameter<std::string>("input_topic", "/mca/input");
    const std::string output_topic =
        declare_parameter<std::string>("output_topic", "/mca/platform_cmd");
    stale_warn_cycles_ = declare_parameter<int>("stale_warn_cycles", 50);
    step_tolerance_ = declare_parameter<double>("step_tolerance", 0.1);

    if (!(time_step > 0.0)) {
      throw std::runtime_error("parameter time_step must be > 0");
    }
    if (config_file.empty()) {
      throw std::runtime_error(
          "parameter config_file is required (path of the 39-line MCA configuration file)");
    }

    // ---- algorithm -------------------------------------------------------------------
    mca::Params params = mca::Params::legacy_defaults();
    params.T = time_step;
    const mca::ConfigResult r = mca::load_legacy_config(config_file, params, legacy_numbers);
    for (const std::string & w : r.warnings) {
      RCLCPP_WARN(get_logger(), "config: %s", w.c_str());
    }
    if (!r.ok) {
      throw std::runtime_error("configuration file: " + r.error);
    }
    time_step_ = time_step;
    algo_ = std::make_unique<mca::Mca>(params);
    RCLCPP_INFO(
      get_logger(), "MCA loaded from %s, T = %.4f s, input %s, output %s", config_file.c_str(),
      time_step_, input_topic.c_str(), output_topic.c_str());

    // ---- topics ----------------------------------------------------------------------
    // Best-effort, keep only the newest sample: a late motion sample is worthless. A
    // best-effort subscriber also connects to a reliable publisher.
    sub_ = create_subscription<mca_msgs::msg::MotionInput>(
      input_topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](mca_msgs::msg::MotionInput::ConstSharedPtr msg) { on_input(*msg); });
    // Reliable: connects to reliable and best-effort subscribers.
    pub_ = create_publisher<geometry_msgs::msg::Vector3>(output_topic, rclcpp::QoS(1).reliable());

    // The timer follows the node clock, so use_sim_time:=true makes it follow /clock.
    timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::duration<double>(time_step_)),
      [this]() { on_tick(); });
  }

private:
  void on_input(const mca_msgs::msg::MotionInput & m)
  {
    latest_.accel_x_pitch = m.accel_x_pitch;
    latest_.accel_y_roll = m.accel_y_roll;
    latest_.angvel_roll = m.angvel_roll;
    latest_.angvel_pitch = m.angvel_pitch;
    latest_.angvel_yaw = m.angvel_yaw;
    latest_.angle_roll = m.angle_roll;
    latest_.angle_pitch = m.angle_pitch;
    fresh_ = true;

    // The filters assume a constant T: warn if the data arrives at another spacing.
    const rclcpp::Time stamp(m.header.stamp);
    if (have_stamp_ && stamp.nanoseconds() != 0) {
      const double dt = (stamp - last_stamp_).seconds();
      if (std::fabs(dt - time_step_) > step_tolerance_ * time_step_) {
        ++bad_spacing_;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "input spacing %.4f s differs from time_step %.4f s (%lu such samples so far)", dt,
          time_step_, bad_spacing_);
      }
    }
    last_stamp_ = stamp;
    have_stamp_ = (stamp.nanoseconds() != 0);
  }

  void on_tick()
  {
    mca::Inputs in = latest_;
    in.valid = fresh_;
    fresh_ = false;

    if (in.valid) {
      if (idle_cycles_ >= stale_warn_cycles_) {
        RCLCPP_INFO(get_logger(), "input resumed after %d cycles without data", idle_cycles_);
      }
      idle_cycles_ = 0;
    } else {
      ++idle_cycles_;
      if (idle_cycles_ == stale_warn_cycles_) {
        RCLCPP_WARN(
          get_logger(), "no input on the input topic for %d cycles (%.2f s)", idle_cycles_,
          idle_cycles_ * time_step_);
      }
    }

    const mca::Outputs out = algo_->step(in);

    geometry_msgs::msg::Vector3 cmd;
    cmd.x = out.roll;
    cmd.y = out.pitch;
    cmd.z = out.yaw;
    pub_->publish(cmd);

    const mca::Stats & s = algo_->stats();
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "steps %lu | KKT cases roll %lu/%lu/%lu pitch %lu/%lu/%lu yaw %lu/%lu/%lu", s.steps,
      s.roll_case[1], s.roll_case[2], s.roll_case[3], s.pitch_case[1], s.pitch_case[2],
      s.pitch_case[3], s.yaw_case[1], s.yaw_case[2], s.yaw_case[3]);
  }

  std::unique_ptr<mca::Mca> algo_;
  double time_step_ = 0.02;
  double step_tolerance_ = 0.1;
  int stale_warn_cycles_ = 50;

  mca::Inputs latest_;
  bool fresh_ = false;
  int idle_cycles_ = 0;

  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  bool have_stamp_ = false;
  unsigned long bad_spacing_ = 0;

  rclcpp::Subscription<mca_msgs::msg::MotionInput>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<McaNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mca_node"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
