// mca_shm_bridge - writes the platform command into the SimTools shared memory (Windows).
//
//   /mca/platform_cmd (Vector3)  --->  shared memory "SRSMotionInterface"  --->  SimTools plugin
//
// Same memory block as the original Motion Interface 1.9: 500 bytes, three doubles
// (roll, pitch, yaw). The block is a Windows object, not a pixi one: SimTools reads it from
// outside the pixi environment, as long as it runs in the same Windows login session.
//
// Notes:
//   - The block only exists while this program (or a reader) holds it open: keep the bridge
//     running while SimTools is in use.
//   - On exit the bridge writes zeros, because a reader that still has the block open
//     (SimTools) would otherwise keep the last command.
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/vector3.hpp"
#include "mca/io.h"
#include "rclcpp/rclcpp.hpp"

class ShmBridge : public rclcpp::Node {
public:
  ShmBridge() : Node("mca_shm_bridge") {
    const std::string topic = declare_parameter<std::string>("input_topic", "/mca/platform_cmd");

    std::string error;
    sink_ = mca::make_shared_memory_sink(error);
    if (!sink_) {
      throw std::runtime_error("shared memory: " + error);
    }
    sink_->write(mca::Outputs());  // start from a known state: all zeros
    RCLCPP_INFO(get_logger(), "writing %s from %s", sink_->describe().c_str(), topic.c_str());

    // Best-effort + newest only: connects to reliable and best-effort publishers alike.
    sub_ = create_subscription<geometry_msgs::msg::Vector3>(
      topic, rclcpp::SensorDataQoS().keep_last(1),
      [this](geometry_msgs::msg::Vector3::ConstSharedPtr m) {
        mca::Outputs out;
        out.roll = m->x;
        out.pitch = m->y;
        out.yaw = m->z;
        sink_->write(out);
        if (!received_) {
          received_ = true;
          RCLCPP_INFO(get_logger(), "first command received");
        }
      });
  }

  ~ShmBridge() override
  {
    if (sink_) {
      sink_->write(mca::Outputs());
    }
  }

private:
  std::unique_ptr<mca::OutputSink> sink_;
  rclcpp::Subscription<geometry_msgs::msg::Vector3>::SharedPtr sub_;
  bool received_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int rc = 0;
  try {
    rclcpp::spin(std::make_shared<ShmBridge>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("mca_shm_bridge"), "%s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  return rc;
}
