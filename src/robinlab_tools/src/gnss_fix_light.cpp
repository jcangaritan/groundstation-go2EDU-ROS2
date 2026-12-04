// gnss_fix_light - shows the RTK state of the ZED-F9P on the Go2 VUI head light.
//
//   no fix / no data   -> light off
//   RTK float          -> blinking
//   RTK fixed          -> light on
//
// Input : ublox_msgs/msg/NavPVT  (flags bit 0 = gnssFixOK, bits 6-7 = carrSoln: 0 none, 1 float, 2 fixed)
// Output: unitree_api/msg/Request on /api/vui/request, api_id 1005, parameter {"brightness": N}
//
// The light is written only when the level changes, plus a periodic refresh in case the VUI
// service missed a request. On Ctrl+C the light is switched off before the node exits.

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <atomic>

#include "rclcpp/rclcpp.hpp"
#include "ublox_msgs/msg/nav_pvt.hpp"
#include "unitree_api/msg/request.hpp"

namespace
{
std::atomic<bool> g_stop{false};
void on_signal(int) {g_stop = true;}
}  // namespace

class GnssFixLight : public rclcpp::Node
{
public:
  enum class Fix {NONE, FLOAT, FIXED};

  GnssFixLight()
  : rclcpp::Node("gnss_fix_light")
  {
    const std::string navpvt_topic = declare_parameter<std::string>("navpvt_topic", "/ublox_gps_node/navpvt");
    const std::string light_topic = declare_parameter<std::string>("light_topic", "/api/vui/request");
    api_id_ = declare_parameter<int64_t>("light_api_id", 1005);
    key_ = declare_parameter<std::string>("light_parameter_key", "brightness");
    level_on_ = declare_parameter<int64_t>("light_on", 10);
    level_off_ = declare_parameter<int64_t>("light_off", 0);
    blink_period_s_ = declare_parameter<double>("blink_period_s", 0.6);   // full on+off cycle in float
    timeout_s_ = declare_parameter<double>("timeout_s", 2.0);             // no NavPVT for this long = no fix
    refresh_s_ = declare_parameter<double>("refresh_s", 2.0);             // re-send the current level

    light_pub_ = create_publisher<unitree_api::msg::Request>(light_topic, 10);
    navpvt_sub_ = create_subscription<ublox_msgs::msg::NavPVT>(
      navpvt_topic, rclcpp::QoS(10),
      [this](const ublox_msgs::msg::NavPVT::SharedPtr m) {on_navpvt(*m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {on_timer();});

    t0_ = std::chrono::steady_clock::now();
    last_msg_ = t0_ - std::chrono::hours(1);
    last_sent_ = t0_ - std::chrono::hours(1);
    RCLCPP_INFO(get_logger(), "[gps_light] watching %s -> %s (off = no fix, blink = float, on = fixed)",
      navpvt_topic.c_str(), light_topic.c_str());
  }

  void switch_off()
  {
    send(level_off_);
  }

private:
  static Fix decode(uint8_t flags)
  {
    const bool fix_ok = (flags & 0x01) != 0;
    const int carr = (flags >> 6) & 0x03;
    if (!fix_ok) {
      return Fix::NONE;
    }
    if (carr == 2) {
      return Fix::FIXED;
    }
    if (carr == 1) {
      return Fix::FLOAT;
    }
    return Fix::NONE;
  }

  static const char * name(Fix f)
  {
    switch (f) {
      case Fix::FIXED: return "RTK FIXED";
      case Fix::FLOAT: return "RTK FLOAT";
      default: return "NO RTK (no fix or no corrections)";
    }
  }

  void on_navpvt(const ublox_msgs::msg::NavPVT & m)
  {
    fix_ = decode(m.flags);
    last_msg_ = std::chrono::steady_clock::now();
  }

  void on_timer()
  {
    const std::chrono::steady_clock::time_point now = std::chrono::steady_clock::now();
    const double age = std::chrono::duration<double>(now - last_msg_).count();
    const Fix fix = (age > timeout_s_) ? Fix::NONE : fix_;

    if (fix != shown_fix_) {
      if (fix == Fix::NONE && age > timeout_s_ && have_seen_data_) {
        RCLCPP_WARN(get_logger(), "[gps_light] no NavPVT for %.1f s -> light off", age);
      } else {
        RCLCPP_INFO(get_logger(), "[gps_light] %s", name(fix));
      }
      shown_fix_ = fix;
    }
    if (age <= timeout_s_) {
      have_seen_data_ = true;
    }

    int64_t level = level_off_;
    if (fix == Fix::FIXED) {
      level = level_on_;
    } else if (fix == Fix::FLOAT) {
      const double t = std::chrono::duration<double>(now - t0_).count();
      const double half = std::max(blink_period_s_ / 2.0, 0.1);
      level = (static_cast<int64_t>(std::floor(t / half)) % 2 == 0) ? level_on_ : level_off_;
    }

    const double since_sent = std::chrono::duration<double>(now - last_sent_).count();
    if (level != last_level_ || since_sent > refresh_s_) {
      send(level);
    }
  }

  void send(int64_t level)
  {
    unitree_api::msg::Request req;
    req.header.identity.api_id = api_id_;
    req.parameter = "{\"" + key_ + "\": " + std::to_string(level) + "}";
    light_pub_->publish(req);
    last_level_ = level;
    last_sent_ = std::chrono::steady_clock::now();
  }

  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr light_pub_;
  rclcpp::Subscription<ublox_msgs::msg::NavPVT>::SharedPtr navpvt_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  int64_t api_id_{1005};
  std::string key_;
  int64_t level_on_{10};
  int64_t level_off_{0};
  double blink_period_s_{0.6};
  double timeout_s_{2.0};
  double refresh_s_{2.0};

  Fix fix_{Fix::NONE};
  Fix shown_fix_{Fix::NONE};
  bool have_seen_data_{false};
  int64_t last_level_{-1};
  std::chrono::steady_clock::time_point t0_;
  std::chrono::steady_clock::time_point last_msg_;
  std::chrono::steady_clock::time_point last_sent_;
};

int main(int argc, char ** argv)
{
  // Own signal handling so the light can be switched off while ROS is still up.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  std::shared_ptr<GnssFixLight> node = std::make_shared<GnssFixLight>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  while (rclcpp::ok() && !g_stop) {
    exec.spin_some(std::chrono::milliseconds(50));
  }
  node->switch_off();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));   // let DDS deliver the last request
  rclcpp::shutdown();
  return 0;
}
