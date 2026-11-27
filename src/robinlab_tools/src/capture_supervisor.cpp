// capture_supervisor: start / stop a field data capture from the Go2 remote, no laptop needed.
//
//   IDLE --(UP held 2 s)--> STARTING --(critical sensors ready + bag recording)--> RECORDING
//     ^                        | failure                                               | DOWN held 2 s
//     +-- after error_hold_s -- ERROR <--------- critical process died ----------- STOPPING --> IDLE
//
// Stop order (always: DOWN, ERROR, Ctrl+C, SIGTERM):
//   1. last motion process (cruise_teleop)       -> nothing commands motion any more
//   2. zero Twist on cmd_vel for stop_settle_s   -> while cmd_vel_bridge is still alive
//   3. the other motion processes (cmd_vel_bridge)
//   4. ros2 bag record (SIGINT, so MCAP closes the file)
//   5. sensors, in reverse start order
//
// VUI light: IDLE off | STARTING/STOPPING slow blink (keep the robot STILL) | RECORDING on | ERROR fast blink
//
// Usage:
//   ros2 run robinlab_tools capture_supervisor --ros-args --params-file capture.yaml
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "unitree_api/msg/request.hpp"
#include "unitree_go/msg/wireless_controller.hpp"

#include "capture_core.hpp"

namespace
{

std::atomic<bool> g_stop_requested{false};

void on_signal(int)
{
  g_stop_requested.store(true);       // async-signal-safe: the main loop does the clean stop
}

double steady_now_s()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string session_stamp()
{
  const std::time_t t = std::time(nullptr);
  char buffer[32];
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", std::localtime(&t));
  return std::string(buffer);
}

enum class State {IDLE, STARTING, RECORDING, STOPPING, ERROR};

const char * state_name(State s)
{
  switch (s) {
    case State::IDLE: return "IDLE";
    case State::STARTING: return "STARTING";
    case State::RECORDING: return "RECORDING";
    case State::STOPPING: return "STOPPING";
    case State::ERROR: return "ERROR";
  }
  return "?";
}

struct ProcessSpec
{
  std::string name;
  std::string cmd;
  bool critical;
  std::string ready;
};

}  // namespace

class CaptureSupervisor : public rclcpp::Node
{
public:
  CaptureSupervisor()
  : rclcpp::Node("capture_supervisor")
  {
    // --- session ---
    session_root_ = declare_parameter<std::string>("session_root", "/root/robinlab_ws/data/captures");
    min_free_gb_ = declare_parameter<double>("min_free_gb", 20.0);
    start_timeout_s_ = declare_parameter<double>("start_timeout_s", 120.0);
    bag_timeout_s_ = declare_parameter<double>("bag_timeout_s", 20.0);
    stop_settle_s_ = declare_parameter<double>("stop_settle_s", 2.0);
    error_hold_s_ = declare_parameter<double>("error_hold_s", 15.0);
    // --- remote ---
    const std::string remote_topic = declare_parameter<std::string>("remote_topic", "/wirelesscontroller");
    const double hold_s = declare_parameter<double>("hold_s", 2.0);
    const double release_gap_s = declare_parameter<double>("release_gap_s", 0.3);
    const std::vector<std::string> bit_names = declare_parameter<std::vector<std::string>>(
      "bit_names", {"R1", "L1", "START", "SELECT", "R2", "L2", "F1", "F2",
        "A", "B", "X", "Y", "UP", "RIGHT", "DOWN", "LEFT"});
    const std::string start_key = declare_parameter<std::string>("start_key", "UP");
    const std::string stop_key = declare_parameter<std::string>("stop_key", "DOWN");
    const std::vector<std::string> forbidden_keys = declare_parameter<std::vector<std::string>>(
      "forbidden_keys", {"R1", "L1", "R2", "L2", "START", "SELECT"});
    debug_keys_ = declare_parameter<bool>("debug_keys", false);
    // --- light (VUI) ---
    const std::string light_topic = declare_parameter<std::string>("light_topic", "/api/vui/request");
    light_api_id_ = declare_parameter<int64_t>("light_api_id", 1005);
    light_key_ = declare_parameter<std::string>("light_parameter_key", "brightness");
    light_on_ = declare_parameter<int64_t>("light_on", 10);
    light_off_ = declare_parameter<int64_t>("light_off", 0);
    slow_period_s_ = declare_parameter<double>("slow_period_s", 1.0);
    fast_period_s_ = declare_parameter<double>("fast_period_s", 0.25);
    // --- motion ---
    const std::string cmd_vel_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    // --- processes (parallel arrays) ---
    sensor_specs_ = read_specs("sensor");
    motion_specs_ = read_specs("motion");
    bag_storage_ = declare_parameter<std::string>("bag_storage", "mcap");
    bag_preset_ = declare_parameter<std::string>("bag_preset", "fastwrite");
    bag_topics_ = declare_parameter<std::vector<std::string>>("bag_topics", std::vector<std::string>{});
    if (bag_topics_.empty()) {
      throw std::runtime_error("bag_topics is empty");
    }

    for (size_t i = 0; i < bit_names.size(); ++i) {
      bits_[bit_names[i]] = static_cast<int>(i);
    }
    uint32_t forbidden = 0;
    for (const std::string & k : forbidden_keys) {
      forbidden |= 1u << bit(k);
    }
    start_hold_ = std::make_unique<robinlab_tools::HoldDetector>(
      bit(start_key), forbidden, 1u << bit(stop_key), hold_s, release_gap_s);
    stop_hold_ = std::make_unique<robinlab_tools::HoldDetector>(
      bit(stop_key), forbidden, 1u << bit(start_key), hold_s, release_gap_s);

    light_pub_ = create_publisher<unitree_api::msg::Request>(light_topic, 10);
    cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_vel_topic, 10);
    remote_sub_ = create_subscription<unitree_go::msg::WirelessController>(
      remote_topic, rclcpp::SensorDataQoS(),
      [this](const unitree_go::msg::WirelessController::SharedPtr m) {on_remote(*m);});
    timer_ = create_wall_timer(std::chrono::milliseconds(100), [this]() {on_timer();});

    state_since_s_ = steady_now_s();
    RCLCPP_INFO(get_logger(), "IDLE. Hold %s %.0f s to start, %s %.0f s to stop. %zu sensors, %zu bag topics.",
      start_key.c_str(), hold_s, stop_key.c_str(), hold_s, sensor_specs_.size(), bag_topics_.size());
  }

  ~CaptureSupervisor() override
  {
    if (worker_.joinable()) {
      worker_.join();
    }
  }

  // Called from main() after a signal, while the ROS context is still valid (zero cmd_vel works).
  void shutdown_capture()
  {
    const State s = state();
    if (s == State::STARTING || s == State::RECORDING || s == State::STOPPING || s == State::ERROR) {
      event("supervisor shutting down: stopping the capture");
      if (worker_.joinable()) {
        worker_.join();                      // a running start/stop finishes first
      }
      stop_all();
    }
    set_light(light_off_);
  }

private:
  // --- configuration helpers ---------------------------------------------------------------------

  std::vector<ProcessSpec> read_specs(const std::string & prefix)
  {
    const std::vector<std::string> names =
      declare_parameter<std::vector<std::string>>(prefix + "_names", std::vector<std::string>{});
    const std::vector<std::string> cmds =
      declare_parameter<std::vector<std::string>>(prefix + "_cmds", std::vector<std::string>{});
    const std::vector<bool> critical =
      declare_parameter<std::vector<bool>>(prefix + "_critical", std::vector<bool>{});
    const std::vector<std::string> ready =
      declare_parameter<std::vector<std::string>>(prefix + "_ready", std::vector<std::string>{});
    if (cmds.size() != names.size() || critical.size() != names.size() ||
      (!ready.empty() && ready.size() != names.size()))
    {
      throw std::runtime_error(prefix + "_names/_cmds/_critical/_ready must have the same length");
    }
    std::vector<ProcessSpec> out;
    for (size_t i = 0; i < names.size(); ++i) {
      out.push_back(ProcessSpec{names[i], cmds[i], critical[i], ready.empty() ? "" : ready[i]});
    }
    return out;
  }

  int bit(const std::string & key) const
  {
    const std::map<std::string, int>::const_iterator it = bits_.find(key);
    if (it == bits_.end()) {
      throw std::runtime_error("unknown key name: " + key);
    }
    return it->second;
  }

  // --- state + logging ---------------------------------------------------------------------------

  State state()
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return state_;
  }

  void set_state(State s)
  {
    State old;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      old = state_;
      state_ = s;
      state_since_s_ = steady_now_s();
    }
    event(std::string("state ") + state_name(old) + " -> " + state_name(s));
  }

  void event(const std::string & text, bool error = false)
  {
    if (error) {
      RCLCPP_ERROR(get_logger(), "%s", text.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
    }
    if (!session_dir_.empty()) {
      std::ofstream f(session_dir_ + "/session.log", std::ios::app);
      f << robinlab_tools::now_iso() << "  [" << state_name(state()) << "] " << text << "\n";
    }
  }

  // --- remote ------------------------------------------------------------------------------------

  void on_remote(const unitree_go::msg::WirelessController & msg)
  {
    const double now = steady_now_s();
    const uint32_t keys = static_cast<uint32_t>(msg.keys);
    if (debug_keys_ && keys != 0) {
      std::string names;
      for (const std::pair<const std::string, int> & b : bits_) {
        if ((keys >> b.second) & 1u) {
          names += (names.empty() ? "" : "+") + b.first;
        }
      }
      RCLCPP_INFO(get_logger(), "keys=0x%04X  %s", keys, names.c_str());
    }
    if (start_hold_->update(keys, now) && state() == State::IDLE) {
      run_worker([this]() {start_capture();});
    }
    if (stop_hold_->update(keys, now) && state() == State::RECORDING) {
      run_worker([this]() {stop_capture();});
    }
  }

  void run_worker(const std::function<void()> & job)
  {
    if (busy_.exchange(true)) {
      return;                                 // a start/stop is already running
    }
    if (worker_.joinable()) {
      worker_.join();
    }
    worker_ = std::thread([this, job]() {job(); busy_.store(false);});
  }

  // --- periodic: light + watchdog ----------------------------------------------------------------

  void on_timer()
  {
    const double now = steady_now_s();
    start_hold_->tick(now);
    stop_hold_->tick(now);
    update_light(now);

    const State s = state();
    if (s == State::RECORDING && !busy_.load()) {
      std::vector<robinlab_tools::ManagedProcess *> all;
      for (const std::unique_ptr<robinlab_tools::ManagedProcess> & p : sensors_) {all.push_back(p.get());}
      if (bag_) {all.push_back(bag_.get());}
      for (const std::unique_ptr<robinlab_tools::ManagedProcess> & p : motion_) {all.push_back(p.get());}
      for (robinlab_tools::ManagedProcess * p : all) {
        if (!p->alive() && !p->stopping()) {
          if (p->critical()) {
            event(p->name() + " died (rc=" + std::to_string(p->return_code()) + "): stopping everything", true);
            run_worker([this]() {fail_capture();});
            return;
          }
          event(p->name() + " died (rc=" + std::to_string(p->return_code()) + "): not critical, continuing");
          p->mark_reported();
        }
      }
    } else if (s == State::ERROR && now >= error_until_s_ && !busy_.load()) {
      set_state(State::IDLE);
    }
  }

  void update_light(double now)
  {
    double since;
    State s;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      s = state_;
      since = now - state_since_s_;
    }
    int64_t level = light_off_;
    if (s == State::RECORDING) {
      level = light_on_;
    } else if (s == State::STARTING || s == State::STOPPING) {
      level = std::fmod(since, slow_period_s_) < slow_period_s_ / 2.0 ? light_on_ : light_off_;
    } else if (s == State::ERROR) {
      level = std::fmod(since, fast_period_s_) < fast_period_s_ / 2.0 ? light_on_ : light_off_;
    }
    if (level != last_level_) {
      set_light(level);
    }
  }

  void set_light(int64_t level)
  {
    unitree_api::msg::Request req;
    req.header.identity.api_id = light_api_id_;
    req.parameter = "{\"" + light_key_ + "\": " + std::to_string(level) + "}";
    light_pub_->publish(req);
    last_level_ = level;
  }

  // --- start ---------------------------------------------------------------------------------------

  std::unique_ptr<robinlab_tools::ManagedProcess> make(const ProcessSpec & spec)
  {
    return std::make_unique<robinlab_tools::ManagedProcess>(
      spec.name, spec.cmd, spec.critical, spec.ready, session_dir_ + "/logs");
  }

  void new_session()
  {
    std::filesystem::create_directories(session_root_);
    const double free_gb = static_cast<double>(std::filesystem::space(session_root_).available) / 1e9;
    if (free_gb < min_free_gb_) {
      throw std::runtime_error("only " + std::to_string(free_gb) + " GB free in " + session_root_);
    }
    session_dir_ = session_root_ + "/" + session_stamp();
    std::filesystem::create_directories(session_dir_ + "/logs");
  }

  static bool bag_has_data(const std::string & bag_dir)
  {
    if (!std::filesystem::is_directory(bag_dir)) {
      return false;
    }
    for (const std::filesystem::directory_entry & e : std::filesystem::directory_iterator(bag_dir)) {
      const std::string ext = e.path().extension().string();
      if ((ext == ".mcap" || ext == ".db3") && e.is_regular_file() && e.file_size() > 0) {
        return true;
      }
    }
    return false;
  }

  static std::string quote(const std::string & s)
  {
    std::string out = "'";
    for (char c : s) {
      out += (c == '\'') ? std::string("'\\''") : std::string(1, c);
    }
    return out + "'";
  }

  void start_capture()
  {
    set_state(State::STARTING);
    try {
      new_session();
      event("session " + session_dir_ + ". Keep the robot STANDING AND STILL.");

      // 1. sensors (in parallel: they do not depend on each other)
      for (const ProcessSpec & spec : sensor_specs_) {
        sensors_.push_back(make(spec));
        if (!sensors_.back()->start()) {
          throw std::runtime_error("could not start " + spec.name);
        }
        event("started " + spec.name + ": " + spec.cmd);
      }
      const double deadline = steady_now_s() + start_timeout_s_;
      for (const std::unique_ptr<robinlab_tools::ManagedProcess> & p : sensors_) {
        while (!p->ready()) {
          if (g_stop_requested.load()) {
            throw std::runtime_error("stop requested during start");
          }
          if (!p->alive()) {
            if (p->critical()) {
              throw std::runtime_error(p->name() + " exited (rc=" + std::to_string(p->return_code()) +
                      ") before being ready, see logs/" + p->name() + ".log");
            }
            break;
          }
          if (steady_now_s() > deadline) {
            if (p->critical()) {
              throw std::runtime_error(p->name() + " not ready after " + std::to_string(start_timeout_s_) +
                      " s, see logs/" + p->name() + ".log");
            }
            break;
          }
          std::this_thread::sleep_for(std::chrono::milliseconds(200));
        }
        event(p->name() + (p->ready() ? ": ready" : ": NOT ready (not critical, continuing)"));
      }

      // 2. bag (only now: every recorded topic already exists)
      const std::string bag_dir = session_dir_ + "/bag";
      std::string cmd = "ros2 bag record -s " + bag_storage_ + " --storage-preset-profile " + bag_preset_ +
        " -o " + quote(bag_dir);
      for (const std::string & t : bag_topics_) {
        cmd += " " + quote(t);
      }
      bag_ = make(ProcessSpec{"rosbag", cmd, true, ""});
      if (!bag_->start()) {
        throw std::runtime_error("could not start rosbag");
      }
      event("started rosbag");
      const double bag_deadline = steady_now_s() + bag_timeout_s_;
      while (!bag_has_data(bag_dir)) {
        if (!bag_->alive()) {
          throw std::runtime_error("rosbag exited (rc=" + std::to_string(bag_->return_code()) +
                  "), see logs/rosbag.log");
        }
        if (steady_now_s() > bag_deadline) {
          throw std::runtime_error("no bag data after " + std::to_string(bag_timeout_s_) + " s");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }

      // 3. motion (last: it is what makes the robot move)
      for (const ProcessSpec & spec : motion_specs_) {
        motion_.push_back(make(spec));
        if (!motion_.back()->start()) {
          throw std::runtime_error("could not start " + spec.name);
        }
        event("started " + spec.name);
      }
      set_state(State::RECORDING);
      event("RECORDING. You can walk. Hold the stop key to finish.");
    } catch (const std::exception & e) {
      event(std::string("start failed: ") + e.what(), true);
      fail_capture();
    }
  }

  // --- stop ----------------------------------------------------------------------------------------

  void stop_all()
  {
    if (!motion_.empty()) {
      event("stopping " + motion_.back()->name() + ": " + motion_.back()->stop(15.0));
    }
    const double end = steady_now_s() + stop_settle_s_;
    while (steady_now_s() < end) {             // the bridge is still alive: the robot gets 0 velocity
      cmd_vel_pub_->publish(geometry_msgs::msg::Twist());
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    for (int i = static_cast<int>(motion_.size()) - 2; i >= 0; --i) {
      event("stopping " + motion_[i]->name() + ": " + motion_[i]->stop(15.0));
    }
    if (bag_) {
      event("stopping rosbag: " + bag_->stop(30.0));
    }
    for (int i = static_cast<int>(sensors_.size()) - 1; i >= 0; --i) {
      event("stopping " + sensors_[i]->name() + ": " + sensors_[i]->stop(15.0));
    }
    motion_.clear();
    bag_.reset();
    sensors_.clear();
  }

  void stop_capture()
  {
    set_state(State::STOPPING);
    stop_all();
    event("capture finished");
    set_state(State::IDLE);
  }

  void fail_capture()
  {
    if (state() != State::STOPPING) {
      set_state(State::STOPPING);
    }
    stop_all();
    error_until_s_ = steady_now_s() + error_hold_s_;
    set_state(State::ERROR);
  }

  // --- members -----------------------------------------------------------------------------------

  std::string session_root_;
  double min_free_gb_;
  double start_timeout_s_;
  double bag_timeout_s_;
  double stop_settle_s_;
  double error_hold_s_;
  bool debug_keys_;
  int64_t light_api_id_;
  std::string light_key_;
  int64_t light_on_;
  int64_t light_off_;
  double slow_period_s_;
  double fast_period_s_;
  std::vector<ProcessSpec> sensor_specs_;
  std::vector<ProcessSpec> motion_specs_;
  std::string bag_storage_;
  std::string bag_preset_;
  std::vector<std::string> bag_topics_;
  std::map<std::string, int> bits_;

  std::unique_ptr<robinlab_tools::HoldDetector> start_hold_;
  std::unique_ptr<robinlab_tools::HoldDetector> stop_hold_;

  rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr light_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Subscription<unitree_go::msg::WirelessController>::SharedPtr remote_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex state_mutex_;
  State state_ = State::IDLE;
  double state_since_s_ = 0.0;
  double error_until_s_ = 0.0;
  int64_t last_level_ = -1;
  std::string session_dir_;
  std::atomic<bool> busy_{false};
  std::thread worker_;

  std::vector<std::unique_ptr<robinlab_tools::ManagedProcess>> sensors_;
  std::unique_ptr<robinlab_tools::ManagedProcess> bag_;
  std::vector<std::unique_ptr<robinlab_tools::ManagedProcess>> motion_;
};

int main(int argc, char ** argv)
{
  // Own signal handling: rclcpp's would invalidate the context before we can publish zero velocity.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, on_signal);
  std::signal(SIGTERM, on_signal);

  std::shared_ptr<CaptureSupervisor> node = std::make_shared<CaptureSupervisor>();
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && !g_stop_requested.load()) {
    executor.spin_once(std::chrono::milliseconds(100));
  }
  node->shutdown_capture();
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
