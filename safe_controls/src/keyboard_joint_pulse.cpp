#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <exception>
#include <iostream>
#include <string>
#include <thread>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include "safe_controls/safety.h"

namespace {

constexpr double kDefaultVelocity = 0.03;
constexpr double kMaxVelocity = 0.08;
constexpr double kMaxAcceleration = 0.2;
constexpr int64_t kDefaultWatchdogMs = 120;
constexpr int64_t kMinWatchdogMs = 50;
constexpr int64_t kMaxWatchdogMs = 500;

int64_t monotonicMilliseconds() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
}

class RawTerminal {
 public:
  RawTerminal() {
    if (!isatty(STDIN_FILENO)) {
      throw std::runtime_error("keyboard_joint_pulse requires an interactive terminal");
    }
    if (tcgetattr(STDIN_FILENO, &original_) != 0) {
      throw std::runtime_error("failed to read terminal settings");
    }
    termios raw = original_;
    raw.c_lflag &= static_cast<unsigned>(~(ICANON | ECHO));
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 1;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
      throw std::runtime_error("failed to set raw terminal mode");
    }
    original_flags_ = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, original_flags_ | O_NONBLOCK);
  }

  ~RawTerminal() {
    tcsetattr(STDIN_FILENO, TCSANOW, &original_);
    if (original_flags_ >= 0) {
      fcntl(STDIN_FILENO, F_SETFL, original_flags_);
    }
  }

  char readKey() const {
    char key = 0;
    const ssize_t count = read(STDIN_FILENO, &key, 1);
    if (count == 1) {
      return key;
    }
    if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      throw std::runtime_error("failed to read keyboard input");
    }
    return 0;
  }

 private:
  termios original_{};
  int original_flags_{-1};
};

void printHelp(double velocity, int64_t watchdog_ms) {
  std::cout << "\nFranka FCI keyboard hold-to-move joint control\n"
            << "  1..7   select joint\n"
            << "  j/l    hold negative/positive velocity on selected joint\n"
            << "  q      quit\n\n"
            << "Velocity: " << velocity << " rad/s\n"
            << "Velocity ramp limit: " << kMaxAcceleration << " rad/s^2\n"
            << "No-key watchdog: " << watchdog_ms
            << " ms, then command returns to zero.\n"
            << "This depends on OS keyboard repeat. If motion feels choppy, hold the key or "
               "increase the watchdog slightly.\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const double velocity =
        argc >= 3 ? safe_controls::parseDouble(argv[2], "velocity_rad_per_s")
                  : kDefaultVelocity;
    const int64_t watchdog_ms =
        argc >= 4 ? static_cast<int64_t>(safe_controls::parseDouble(argv[3], "watchdog_ms"))
                  : kDefaultWatchdogMs;
    if (velocity <= 0.0 || velocity > kMaxVelocity) {
      throw std::invalid_argument("velocity_rad_per_s must be in (0.0, 0.08]");
    }
    if (watchdog_ms < kMinWatchdogMs || watchdog_ms > kMaxWatchdogMs) {
      throw std::invalid_argument("watchdog_ms must be in [50, 500]");
    }

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    safe_controls::setConservativeBehavior(robot);

    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to enter keyboard control while robot reports errors.\n";
      return 2;
    }
    if (!safe_controls::requireTypedYes("FCI keyboard hold-to-move joint control")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    printHelp(velocity, watchdog_ms);
    std::atomic<int> selected_joint{0};
    std::atomic<int> active_joint{-1};
    std::atomic<int> active_direction{0};
    std::atomic<int64_t> last_command_ms{0};
    std::atomic<bool> running{true};
    std::cout << "selected joint 1\n";

    RawTerminal terminal;

    std::thread keyboard_thread([&]() {
      while (running.load()) {
        const char key = terminal.readKey();
        if (key == 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        if (key == 'q') {
          running.store(false);
        } else if (key >= '1' && key <= '7') {
          selected_joint.store(key - '1');
          active_joint.store(-1);
          active_direction.store(0);
          std::cout << "selected joint " << (key - '0') << "\n";
        } else if (key == 'j' || key == 'l') {
          active_joint.store(selected_joint.load());
          active_direction.store(key == 'j' ? -1 : 1);
          last_command_ms.store(monotonicMilliseconds());
        }
      }
    });

    std::array<double, 7> command_dq{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    try {
      robot.control([&](const franka::RobotState& state,
                        franka::Duration period) -> franka::JointVelocities {
        std::array<double, 7> target_dq{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        if (!running.load() || safe_controls::stateHasErrors(state)) {
          running.store(false);
          return franka::MotionFinished(franka::JointVelocities(target_dq));
        }

        const int joint = active_joint.load();
        const int direction = active_direction.load();
        const int64_t age_ms = monotonicMilliseconds() - last_command_ms.load();
        if (joint >= 0 && joint < 7 && direction != 0 && age_ms <= watchdog_ms) {
          target_dq.at(static_cast<size_t>(joint)) = static_cast<double>(direction) * velocity;
        }

        const double max_delta = kMaxAcceleration * period.toSec();
        for (size_t i = 0; i < command_dq.size(); ++i) {
          const double delta = target_dq[i] - command_dq[i];
          if (delta > max_delta) {
            command_dq[i] += max_delta;
          } else if (delta < -max_delta) {
            command_dq[i] -= max_delta;
          } else {
            command_dq[i] = target_dq[i];
          }
        }
        return franka::JointVelocities(command_dq);
      });
    } catch (...) {
      running.store(false);
      if (keyboard_thread.joinable()) {
        keyboard_thread.join();
      }
      throw;
    }

    running.store(false);
    if (keyboard_thread.joinable()) {
      keyboard_thread.join();
    }

    std::cout << "Exiting keyboard control.\n";
    safe_controls::printCompactState(robot.readOnce());
    return 0;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
