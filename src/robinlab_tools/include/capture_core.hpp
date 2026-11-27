// capture_core.hpp - pieces of capture_supervisor that do not need ROS (testable with g++ alone).
//
//   ManagedProcess : one child command in its own process group (setsid), output to a log file,
//                    "ready" when a regex appears in its output, stopped SIGINT -> SIGTERM -> SIGKILL.
//   HoldDetector   : fires once when a remote key is held N seconds with no forbidden key pressed.
#pragma once

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <mutex>
#include <optional>
#include <regex>
#include <string>
#include <thread>
#include <vector>

#include <fcntl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

namespace robinlab_tools
{

inline std::string now_iso()
{
  const std::chrono::system_clock::time_point now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  const long ms = static_cast<long>(
    std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
  char buffer[64];
  std::strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%S", std::localtime(&t));
  char out[80];
  std::snprintf(out, sizeof(out), "%s.%03ld", buffer, ms);
  return std::string(out);
}

class ManagedProcess
{
public:
  ManagedProcess(
    const std::string & name, const std::string & cmd, bool critical,
    const std::string & ready_regex, const std::string & log_dir)
  : name_(name), cmd_(cmd), critical_(critical), has_regex_(!ready_regex.empty()),
    log_path_(log_dir + "/" + name + ".log")
  {
    if (has_regex_) {
      ready_regex_ = std::regex(ready_regex);
    }
  }

  ~ManagedProcess()
  {
    stop(5.0);
    if (reader_.joinable()) {
      reader_.join();
    }
  }

  ManagedProcess(const ManagedProcess &) = delete;
  ManagedProcess & operator=(const ManagedProcess &) = delete;

  const std::string & name() const {return name_;}
  const std::string & cmd() const {return cmd_;}
  bool critical() const {return critical_;}
  bool ready() const {return ready_.load();}
  bool stopping() const {return stopping_.load();}
  void mark_reported() {stopping_.store(true);}

  // Start "bash -c 'export ...; exec <cmd>'" in a new session (its own process group).
  bool start()
  {
    int fds[2];
    if (pipe(fds) != 0) {
      return false;
    }
    // Everything the child needs is built BEFORE fork: after fork in a multithreaded program only
    // async-signal-safe calls are allowed (setsid, dup2, close, execv).
    const std::string script =
      "export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0; exec " + cmd_;
    std::vector<char *> argv = {
      const_cast<char *>("bash"), const_cast<char *>("-c"), const_cast<char *>(script.c_str()), nullptr};

    const pid_t pid = fork();
    if (pid < 0) {
      close(fds[0]);
      close(fds[1]);
      return false;
    }
    if (pid == 0) {                       // child
      setsid();
      dup2(fds[1], STDOUT_FILENO);
      dup2(fds[1], STDERR_FILENO);
      const int devnull = open("/dev/null", O_RDONLY);
      if (devnull >= 0) {
        dup2(devnull, STDIN_FILENO);
      }
      close(fds[0]);
      close(fds[1]);
      execv("/bin/bash", argv.data());
      _exit(127);
    }
    close(fds[1]);                        // parent
    pid_ = pid;
    read_fd_ = fds[0];
    if (!has_regex_) {
      ready_.store(true);
    }
    reader_ = std::thread([this]() {read_output();});
    return true;
  }

  bool alive()
  {
    std::lock_guard<std::mutex> lock(wait_mutex_);
    if (pid_ <= 0 || exit_code_.has_value()) {
      return false;
    }
    int status = 0;
    const pid_t r = waitpid(pid_, &status, WNOHANG);
    if (r == 0) {
      return true;
    }
    exit_code_ = (r == pid_ && WIFEXITED(status)) ? WEXITSTATUS(status) :
      (r == pid_ && WIFSIGNALED(status)) ? 128 + WTERMSIG(status) : -1;
    return false;
  }

  int return_code() const {return exit_code_.value_or(-1);}

  // SIGINT the whole group, escalate if it does not exit. Returns how it ended.
  std::string stop(double sigint_timeout_s)
  {
    stopping_.store(true);
    if (!alive()) {
      return "not running";
    }
    const std::vector<std::pair<int, double>> plan = {
      {SIGINT, sigint_timeout_s}, {SIGTERM, 5.0}, {SIGKILL, 5.0}};
    for (const std::pair<int, double> & step : plan) {
      killpg(pid_, step.first);          // pid == pgid because of setsid()
      const std::chrono::steady_clock::time_point deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(step.second));
      while (std::chrono::steady_clock::now() < deadline) {
        if (!alive()) {
          return std::string("exited after ") + (step.first == SIGINT ? "SIGINT" :
                 step.first == SIGTERM ? "SIGTERM" : "SIGKILL");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
    return "did not exit after SIGKILL";
  }

private:
  void read_output()
  {
    std::ofstream log(log_path_, std::ios::app);
    log << "# " << now_iso() << "  $ " << cmd_ << "\n";
    std::string line;
    char buffer[4096];
    while (true) {
      const ssize_t n = read(read_fd_, buffer, sizeof(buffer));
      if (n <= 0) {
        break;                              // child (and all its writers) closed the pipe
      }
      for (ssize_t i = 0; i < n; ++i) {
        line.push_back(buffer[i]);
        if (buffer[i] == '\n') {
          log << line;
          log.flush();
          if (has_regex_ && !ready_.load() && std::regex_search(line, ready_regex_)) {
            ready_.store(true);
          }
          line.clear();
        }
      }
    }
    if (!line.empty()) {
      log << line << "\n";
    }
    close(read_fd_);
  }

  std::string name_;
  std::string cmd_;
  bool critical_;
  bool has_regex_;
  std::regex ready_regex_;
  std::string log_path_;
  pid_t pid_ = -1;
  int read_fd_ = -1;
  std::thread reader_;
  std::mutex wait_mutex_;
  std::optional<int> exit_code_;
  std::atomic<bool> ready_{false};
  std::atomic<bool> stopping_{false};
};

// The Go2 remote only publishes while a key is pressed: a silence longer than release_gap_s
// means "everything released" (call tick() periodically).
class HoldDetector
{
public:
  HoldDetector(int bit, uint32_t forbidden_mask, uint32_t other_mask, double hold_s, double release_gap_s)
  : bit_(bit), forbidden_mask_(forbidden_mask), other_mask_(other_mask), hold_s_(hold_s),
    release_gap_s_(release_gap_s) {}

  bool update(uint32_t keys, double now_s)
  {
    last_msg_s_ = now_s;
    const bool pressed = ((keys >> bit_) & 1u) && !(keys & forbidden_mask_) && !(keys & other_mask_);
    if (!pressed) {
      held_since_s_.reset();
      armed_ = true;
      return false;
    }
    if (!armed_) {
      return false;                          // must be released before it can fire again
    }
    if (!held_since_s_.has_value()) {
      held_since_s_ = now_s;
      return false;
    }
    if (now_s - held_since_s_.value() >= hold_s_) {
      armed_ = false;
      held_since_s_.reset();
      return true;
    }
    return false;
  }

  void tick(double now_s)
  {
    if (now_s - last_msg_s_ > release_gap_s_) {
      held_since_s_.reset();
      armed_ = true;
    }
  }

private:
  int bit_;
  uint32_t forbidden_mask_;
  uint32_t other_mask_;
  double hold_s_;
  double release_gap_s_;
  std::optional<double> held_since_s_;
  bool armed_ = true;
  double last_msg_s_ = 0.0;
};

}  // namespace robinlab_tools
