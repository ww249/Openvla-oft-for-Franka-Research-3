#include <array>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <exception>
#include <cmath>
#include <iostream>
#include <string>
#include <thread>

#include <fcntl.h>
#include <linux/input.h>
#include <termios.h>
#include <unistd.h>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include "safe_controls/safety.h"

namespace {

constexpr double kDefaultLinearVelocity = 0.06;
constexpr double kMaxLinearVelocity = 0.15;
constexpr double kMaxLinearAcceleration = 0.4;
constexpr double kStopVelocityEpsilon = 1e-4;
constexpr double kStopSettleSeconds = 0.35;
constexpr double kCarryVelocityScale = 0.5;
constexpr double kSafeLiftVelocity = 0.025;
constexpr double kSafeLiftDistance = 0.05;
constexpr double kLiftSettleSeconds = 0.35;
constexpr double kDefaultGripperStep = 0.005;
constexpr double kDefaultGripperSpeed = 0.04;
constexpr double kDefaultGraspWidth = 0.0;
constexpr double kDefaultGraspEpsilonInner = 0.005;
constexpr double kDefaultGraspSpeed = 0.04;
constexpr double kDefaultGraspForce = 30.0;
constexpr double kGraspWidthThreshold = 0.01;
constexpr double kMaxGripperStep = 0.02;
constexpr double kMaxGripperSpeed = 0.08;
constexpr double kMaxGraspForce = 60.0;
constexpr double kMaxPayloadMass = 1.0;
constexpr double kJointLimitMargin = 0.08;
constexpr int64_t kDefaultWatchdogMs = 120;
constexpr int64_t kMinWatchdogMs = 50;
constexpr int64_t kMaxWatchdogMs = 500;
constexpr const char* kDefaultInputDevice =
    "/dev/input/by-path/platform-i8042-serio-0-event-kbd";
constexpr std::array<double, 7> kJointLowerLimits{
    {-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973}};
constexpr std::array<double, 7> kJointUpperLimits{
    {2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973}};

int64_t monotonicMilliseconds() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
}

class RawTerminal {
 public:
  RawTerminal() {
    if (!isatty(STDIN_FILENO)) {
      throw std::runtime_error("keyboard_cartesian_velocity requires an interactive terminal");
    }
    if (tcgetattr(STDIN_FILENO, &original_) != 0) {
      throw std::runtime_error("failed to read terminal settings");
    }
    tcflush(STDIN_FILENO, TCIFLUSH);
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
    tcflush(STDIN_FILENO, TCIFLUSH);
    tcsetattr(STDIN_FILENO, TCSANOW, &original_);
    tcflush(STDIN_FILENO, TCIFLUSH);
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

class EvdevKeyboard {
 public:
  explicit EvdevKeyboard(const std::string& path) {
    fd_ = open(path.c_str(), O_RDONLY | O_NONBLOCK);
    if (fd_ < 0) {
      throw std::runtime_error("failed to open input device " + path);
    }
  }

  ~EvdevKeyboard() {
    if (fd_ >= 0) {
      close(fd_);
    }
  }

  bool readKeyEvent(uint16_t& code, int32_t& value) const {
    input_event event{};
    const ssize_t count = read(fd_, &event, sizeof(event));
    if (count == static_cast<ssize_t>(sizeof(event))) {
      if (event.type == EV_KEY) {
        code = event.code;
        value = event.value;
        return true;
      }
      return false;
    }
    if (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      throw std::runtime_error("failed to read input event");
    }
    return false;
  }

 private:
  int fd_{-1};
};

void printHelp(
    double velocity, int64_t watchdog_ms, double payload_mass, const std::string& input_device) {
  std::cout << "\nFranka FCI keyboard Cartesian velocity control\n"
            << "Base/world-frame translation keys:\n"
            << "  w/s    +X / -X\n"
            << "  a/d    +Y / -Y\n"
            << "  r/f    +Z up / -Z down\n"
            << "  [/]    close / open gripper by one small step\n"
            << "  g      grasp object and hold\n"
            << "  o      fully open gripper\n"
            << "  t      safe lift +Z by " << kSafeLiftDistance << " m\n"
            << "  m      toggle latched multi-axis mode\n"
            << "  space  stop translation in latched mode\n"
            << "  q      quit\n\n"
            << "Linear velocity: " << velocity << " m/s\n"
            << "Carry-mode velocity scale after grasp: " << kCarryVelocityScale << "\n"
            << "Linear acceleration ramp limit: " << kMaxLinearAcceleration << " m/s^2\n"
            << "Gripper step: " << kDefaultGripperStep << " m, speed: "
            << kDefaultGripperSpeed << " m/s\n"
            << "Grasp closes toward " << kDefaultGraspWidth << " m, speed: "
            << kDefaultGraspSpeed << " m/s, force: " << kDefaultGraspForce << " N\n"
            << "Grasp success rule: final width > " << kGraspWidthThreshold
            << " m; otherwise open fully.\n"
            << "Configured payload mass: " << payload_mass << " kg\n"
            << "Input mode: "
            << (input_device.empty() ? "terminal fallback" : "evdev " + input_device) << "\n"
            << "No-key watchdog: " << watchdog_ms
            << " ms in terminal fallback; evdev stops on key release.\n"
            << "Latched mode is only for terminal fallback; evdev uses real key-up/key-down.\n"
            << "Orientation velocity is always zero.\n";
}

void runGripperStep(franka::Gripper& gripper, double delta_width) {
  const franka::GripperState before = gripper.readOnce();
  const double target_width = std::clamp(before.width + delta_width, 0.0, before.max_width);
  if (std::abs(target_width - before.width) < 1e-5) {
    std::cout << "gripper already at limit, width=" << before.width << " m\n";
    return;
  }
  const bool reached = gripper.move(target_width, kDefaultGripperSpeed);
  const franka::GripperState after = gripper.readOnce();
  std::cout << "gripper width " << before.width << " -> " << after.width
            << " m, reached=" << std::boolalpha << reached << "\n";
}

bool runGripperGrasp(franka::Gripper& gripper) {
  const franka::GripperState before = gripper.readOnce();
  if (before.max_width <= 0.0) {
    throw std::runtime_error("gripper max_width is invalid; homing may be required");
  }

  const double target_width = kDefaultGraspWidth;
  const double epsilon_inner = kDefaultGraspEpsilonInner;
  const double epsilon_outer = before.max_width;
  const bool grasped = gripper.grasp(
      target_width, kDefaultGraspSpeed, kDefaultGraspForce, epsilon_inner, epsilon_outer);
  const franka::GripperState after = gripper.readOnce();
  const bool width_rule_grasped = after.width > kGraspWidthThreshold;
  std::cout << "grasp command sdk_grasped=" << std::boolalpha << grasped
            << ", width_rule_grasped=" << width_rule_grasped
            << ", width " << before.width << " -> " << after.width
            << " m, is_grasped=" << after.is_grasped << "\n";

  if (!width_rule_grasped) {
    const bool opened = gripper.move(after.max_width, kDefaultGripperSpeed);
    const franka::GripperState opened_state = gripper.readOnce();
    std::cout << "grasp failed by width rule; opened to " << opened_state.width
              << " m, reached=" << opened << ", is_grasped=" << opened_state.is_grasped
              << "\n";
    return false;
  } else {
    std::cout << "grasp accepted by width rule; holding object.\n";
    return true;
  }
}

bool runGripperOpen(franka::Gripper& gripper) {
  const franka::GripperState before = gripper.readOnce();
  const bool reached = gripper.move(before.max_width, kDefaultGripperSpeed);
  const franka::GripperState after = gripper.readOnce();
  std::cout << "open command width " << before.width << " -> " << after.width
            << " m, reached=" << std::boolalpha << reached
            << ", is_grasped=" << after.is_grasped << "\n";
  return reached;
}

bool keyToAxisDirection(char key, size_t& axis, int& direction) {
  if (key == 'w' || key == 's') {
    axis = 0;
    direction = key == 'w' ? 1 : -1;
    return true;
  }
  if (key == 'a' || key == 'd') {
    axis = 1;
    direction = key == 'a' ? 1 : -1;
    return true;
  }
  if (key == 'r' || key == 'f') {
    axis = 2;
    direction = key == 'r' ? 1 : -1;
    return true;
  }
  return false;
}

bool codeToAxisDirection(uint16_t code, size_t& axis, int& direction) {
  switch (code) {
    case KEY_W:
      axis = 0;
      direction = 1;
      return true;
    case KEY_S:
      axis = 0;
      direction = -1;
      return true;
    case KEY_A:
      axis = 1;
      direction = 1;
      return true;
    case KEY_D:
      axis = 1;
      direction = -1;
      return true;
    case KEY_R:
      axis = 2;
      direction = 1;
      return true;
    case KEY_F:
      axis = 2;
      direction = -1;
      return true;
    default:
      return false;
  }
}

bool liftAllowed(const franka::RobotState& state) {
  bool allowed = true;
  for (size_t i = 0; i < state.q.size(); ++i) {
    const double lower_margin = state.q[i] - kJointLowerLimits[i];
    const double upper_margin = kJointUpperLimits[i] - state.q[i];
    if (lower_margin < kJointLimitMargin || upper_margin < kJointLimitMargin) {
      std::cerr << "safe lift refused: joint " << (i + 1) << " near limit, q=" << state.q[i]
                << ", lower_margin=" << lower_margin << ", upper_margin=" << upper_margin
                << "\n";
      allowed = false;
    }
  }
  return allowed;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const double velocity =
        argc >= 3 ? safe_controls::parseDouble(argv[2], "linear_velocity_m_per_s")
                  : kDefaultLinearVelocity;
    const int64_t watchdog_ms =
        argc >= 4 ? static_cast<int64_t>(safe_controls::parseDouble(argv[3], "watchdog_ms"))
                  : kDefaultWatchdogMs;
    const double payload_mass =
        argc >= 5 ? safe_controls::parseDouble(argv[4], "payload_mass_kg") : 0.0;
    std::string input_device = kDefaultInputDevice;
    if (argc >= 6) {
      input_device = std::string(argv[5]) == "default" ? kDefaultInputDevice : argv[5];
      if (input_device == "none") {
        input_device.clear();
      }
    }
    if (velocity <= 0.0 || velocity > kMaxLinearVelocity) {
      throw std::invalid_argument("linear_velocity_m_per_s must be in (0.0, 0.15]");
    }
    if (watchdog_ms < kMinWatchdogMs || watchdog_ms > kMaxWatchdogMs) {
      throw std::invalid_argument("watchdog_ms must be in [50, 500]");
    }
    if (kDefaultGripperStep <= 0.0 || kDefaultGripperStep > kMaxGripperStep) {
      throw std::invalid_argument("internal gripper step must be in (0.0, 0.02]");
    }
    if (kDefaultGripperSpeed <= 0.0 || kDefaultGripperSpeed > kMaxGripperSpeed) {
      throw std::invalid_argument("internal gripper speed must be in (0.0, 0.08]");
    }
    if (kDefaultGraspSpeed <= 0.0 || kDefaultGraspSpeed > kMaxGripperSpeed) {
      throw std::invalid_argument("internal grasp speed must be in (0.0, 0.08]");
    }
    if (kDefaultGraspForce <= 0.0 || kDefaultGraspForce > kMaxGraspForce) {
      throw std::invalid_argument("internal grasp force must be in (0.0, 60.0]");
    }
    if (payload_mass < 0.0 || payload_mass > kMaxPayloadMass) {
      throw std::invalid_argument("payload_mass_kg must be in [0.0, 1.0]");
    }

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    franka::Gripper gripper(hostname);
    safe_controls::setConservativeBehavior(robot);
    if (payload_mass > 0.0) {
      robot.setLoad(
          payload_mass,
          {{0.0, 0.0, 0.04}},
          {{0.0001, 0.0, 0.0, 0.0, 0.0001, 0.0, 0.0, 0.0, 0.0001}});
    }

    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to enter Cartesian control while robot reports errors.\n";
      return 2;
    }
    std::cout << "O_T_EE translation: [" << before.O_T_EE[12] << ", " << before.O_T_EE[13]
              << ", " << before.O_T_EE[14] << "] m\n";
    const franka::GripperState gripper_before = gripper.readOnce();
    std::cout << "gripper width: " << gripper_before.width << " m, max_width: "
              << gripper_before.max_width << " m, is_grasped: " << std::boolalpha
              << gripper_before.is_grasped << "\n";
    if (!safe_controls::requireTypedYes("FCI keyboard Cartesian velocity control")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    printHelp(velocity, watchdog_ms, payload_mass, input_device);
    RawTerminal terminal;
    std::array<std::atomic<int>, 3> active_direction{};
    std::array<std::atomic<int64_t>, 3> last_command_ms{};
    for (size_t i = 0; i < active_direction.size(); ++i) {
      active_direction[i].store(0);
      last_command_ms[i].store(0);
    }
    std::atomic<bool> running{true};
    std::atomic<bool> carrying_object{false};
    std::atomic<bool> lift_requested{false};
    std::atomic<bool> latched_mode{false};
    std::atomic<bool> evdev_mode_active{false};
    std::atomic<bool> gripper_busy{false};
    std::thread gripper_thread;
    std::atomic<bool> drain_terminal{!input_device.empty()};

    auto startGripperCommand = [&](char key) {
      if (gripper_busy.exchange(true)) {
        return;
      }
      if (gripper_thread.joinable()) {
        gripper_thread.join();
      }
      gripper_thread = std::thread(
          [&gripper, &gripper_busy, &carrying_object, &lift_requested, key]() {
        try {
          if (key == '[' || key == ']') {
            const double delta_width = key == '[' ? -kDefaultGripperStep : kDefaultGripperStep;
            runGripperStep(gripper, delta_width);
          } else if (key == 'g') {
            const bool grasped = runGripperGrasp(gripper);
            carrying_object.store(grasped);
            if (grasped) {
              lift_requested.store(true);
            }
          } else {
            if (runGripperOpen(gripper)) {
              carrying_object.store(false);
            }
          }
        } catch (const franka::Exception& e) {
          std::cerr << "gripper libfranka error: " << e.what() << "\n";
        } catch (const std::exception& e) {
          std::cerr << "gripper error: " << e.what() << "\n";
        }
        gripper_busy.store(false);
      });
    };

    auto handleTerminalKey = [&](char key) {
        if (key == 'q') {
          running.store(false);
        } else if (key == 'm') {
          const bool enabled = !latched_mode.load();
          latched_mode.store(enabled);
          for (auto& direction : active_direction) {
            direction.store(0);
          }
          std::cout << (enabled ? "latched multi-axis mode on\n" : "latched multi-axis mode off\n");
        } else if (key == ' ') {
          for (auto& direction : active_direction) {
            direction.store(0);
          }
          std::cout << "translation stopped\n";
        } else if (key == 'w' || key == 's' || key == 'a' || key == 'd' || key == 'r' ||
                   key == 'f') {
          if (key == 'w' || key == 's') {
            active_direction[0].store(key == 'w' ? 1 : -1);
            last_command_ms[0].store(monotonicMilliseconds());
          } else if (key == 'a' || key == 'd') {
            active_direction[1].store(key == 'a' ? 1 : -1);
            last_command_ms[1].store(monotonicMilliseconds());
          } else {
            active_direction[2].store(key == 'r' ? 1 : -1);
            last_command_ms[2].store(monotonicMilliseconds());
          }
          if (latched_mode.load()) {
            for (auto& last_ms : last_command_ms) {
              last_ms.store(monotonicMilliseconds());
            }
          }
        } else if (key == 't') {
          lift_requested.store(true);
        } else if (key == '[' || key == ']' || key == 'g' || key == 'o') {
          startGripperCommand(key);
        }
    };

    auto handleEvdevKey = [&](uint16_t code, int32_t value) {
      if (value == 2) {
        return;
      }
      size_t axis = 0;
      int direction = 0;
      if (codeToAxisDirection(code, axis, direction)) {
        if (value == 1) {
          active_direction[axis].store(direction);
          last_command_ms[axis].store(monotonicMilliseconds());
        } else if (value == 0 && active_direction[axis].load() == direction) {
          active_direction[axis].store(0);
        }
        return;
      }
      if (value != 1) {
        return;
      }
      if (code == KEY_Q) {
        running.store(false);
      } else if (code == KEY_SPACE) {
        for (auto& direction_ref : active_direction) {
          direction_ref.store(0);
        }
        std::cout << "translation stopped\n";
      } else if (code == KEY_T) {
        lift_requested.store(true);
      } else if (code == KEY_G) {
        startGripperCommand('g');
      } else if (code == KEY_O) {
        startGripperCommand('o');
      } else if (code == KEY_LEFTBRACE) {
        startGripperCommand('[');
      } else if (code == KEY_RIGHTBRACE) {
        startGripperCommand(']');
      }
    };

    std::thread keyboard_thread([&]() {
      if (!input_device.empty()) {
        try {
          EvdevKeyboard keyboard(input_device);
          evdev_mode_active.store(true);
          while (running.load()) {
            uint16_t code = 0;
            int32_t value = 0;
            if (keyboard.readKeyEvent(code, value)) {
              handleEvdevKey(code, value);
            } else {
              std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
          }
          return;
        } catch (const std::exception& e) {
          evdev_mode_active.store(false);
          std::cerr << "evdev input unavailable: " << e.what()
                    << "\nFalling back to terminal input; key release cannot be detected there.\n";
        }
      }

      while (running.load()) {
        const char key = terminal.readKey();
        if (key == 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        handleTerminalKey(key);
      }
    });
    std::thread terminal_drain_thread([&]() {
      while (running.load() && drain_terminal.load()) {
        terminal.readKey();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    });

    std::array<double, 6> command{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    bool lift_active = false;
    bool lift_settling = false;
    double lift_start_z = 0.0;
    double lift_settle_elapsed = 0.0;
    double stop_settle_elapsed = 0.0;
    try {
      robot.control([&](const franka::RobotState& state,
                        franka::Duration period) -> franka::CartesianVelocities {
        std::array<double, 6> target{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        if (safe_controls::stateHasErrors(state)) {
          running.store(false);
        }

        if (running.load()) {
          const double active_velocity =
              velocity * (carrying_object.load() ? kCarryVelocityScale : 1.0);
          if (lift_requested.exchange(false)) {
            for (auto& direction : active_direction) {
              direction.store(0);
            }
            if (liftAllowed(state)) {
              lift_active = true;
              lift_settling = false;
              lift_settle_elapsed = 0.0;
              lift_start_z = state.O_T_EE[14];
              std::cout << "safe lift started from z=" << lift_start_z << " m\n";
            } else {
              lift_active = false;
              lift_settling = true;
              lift_settle_elapsed = 0.0;
              std::cerr << "safe lift cancelled; move away from joint limits manually first.\n";
            }
          }
          if (lift_active) {
            const double lifted = state.O_T_EE[14] - lift_start_z;
            if (lifted < kSafeLiftDistance) {
              target[2] = kSafeLiftVelocity;
            } else {
              lift_active = false;
              lift_settling = true;
              lift_settle_elapsed = 0.0;
              std::cout << "safe lift finished, dz=" << lifted << " m\n";
            }
          } else if (lift_settling) {
            const bool command_stopped =
                std::abs(command[0]) <= kStopVelocityEpsilon &&
                std::abs(command[1]) <= kStopVelocityEpsilon &&
                std::abs(command[2]) <= kStopVelocityEpsilon;
            if (command_stopped) {
              lift_settle_elapsed += period.toSec();
            } else {
              lift_settle_elapsed = 0.0;
            }
            if (lift_settle_elapsed >= kLiftSettleSeconds) {
              lift_settling = false;
              std::cout << "safe lift settled.\n";
            }
          } else {
            double norm = 0.0;
            const int64_t now_ms = monotonicMilliseconds();
            for (size_t axis = 0; axis < 3; ++axis) {
              const int direction = active_direction[axis].load();
              const int64_t age_ms = now_ms - last_command_ms[axis].load();
              if (direction != 0 &&
                  (evdev_mode_active.load() || latched_mode.load() || age_ms <= watchdog_ms)) {
                target[axis] = static_cast<double>(direction);
                norm += 1.0;
              } else if (!evdev_mode_active.load() && !latched_mode.load() &&
                         age_ms > watchdog_ms) {
                active_direction[axis].store(0);
              }
            }
            if (norm > 0.0) {
              const double scale = active_velocity / std::sqrt(norm);
              for (size_t axis = 0; axis < 3; ++axis) {
                target[axis] *= scale;
              }
            }
          }
        } else {
          lift_active = false;
          for (auto& direction : active_direction) {
            direction.store(0);
          }
        }

        const double max_delta = kMaxLinearAcceleration * period.toSec();
        for (size_t i = 0; i < 3; ++i) {
          const double delta = target[i] - command[i];
          if (delta > max_delta) {
            command[i] += max_delta;
          } else if (delta < -max_delta) {
            command[i] -= max_delta;
          } else {
            command[i] = target[i];
          }
        }
        if (!running.load() && std::abs(command[0]) <= kStopVelocityEpsilon &&
            std::abs(command[1]) <= kStopVelocityEpsilon &&
            std::abs(command[2]) <= kStopVelocityEpsilon) {
          stop_settle_elapsed += period.toSec();
          if (stop_settle_elapsed >= kStopSettleSeconds) {
            std::array<double, 6> stop{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
            return franka::MotionFinished(franka::CartesianVelocities(stop));
          }
        } else {
          stop_settle_elapsed = 0.0;
        }
        return franka::CartesianVelocities(command);
      });
    } catch (...) {
      running.store(false);
      drain_terminal.store(false);
      if (keyboard_thread.joinable()) {
        keyboard_thread.join();
      }
      if (terminal_drain_thread.joinable()) {
        terminal_drain_thread.join();
      }
      if (gripper_thread.joinable()) {
        gripper_thread.join();
      }
      throw;
    }

    running.store(false);
    drain_terminal.store(false);
    if (keyboard_thread.joinable()) {
      keyboard_thread.join();
    }
    if (terminal_drain_thread.joinable()) {
      terminal_drain_thread.join();
    }
    if (gripper_thread.joinable()) {
      gripper_thread.join();
    }
    try {
      std::cout << "Opening gripper before exit.\n";
      runGripperOpen(gripper);
      carrying_object.store(false);
    } catch (const franka::Exception& e) {
      std::cerr << "gripper open-before-exit libfranka error: " << e.what() << "\n";
    } catch (const std::exception& e) {
      std::cerr << "gripper open-before-exit error: " << e.what() << "\n";
    }

    const franka::RobotState after = robot.readOnce();
    const franka::GripperState gripper_after = gripper.readOnce();
    std::cout << "Exiting Cartesian keyboard control.\n";
    safe_controls::printCompactState(after);
    std::cout << "O_T_EE translation: [" << after.O_T_EE[12] << ", " << after.O_T_EE[13]
              << ", " << after.O_T_EE[14] << "] m\n";
    std::cout << "gripper width: " << gripper_after.width << " m, is_grasped: "
              << std::boolalpha << gripper_after.is_grasped << "\n";
    return safe_controls::stateHasErrors(after) ? 2 : 0;
  } catch (const franka::ControlException& e) {
    std::cerr << "libfranka control error: " << e.what() << "\n";
    try {
      franka::Robot recovery_robot(safe_controls::robotHostname(argc, argv),
                                   franka::RealtimeConfig::kIgnore);
      const franka::RobotState error_state = recovery_robot.readOnce();
      safe_controls::printCompactState(error_state);
      if (safe_controls::stateHasErrors(error_state)) {
        std::cerr << "Attempting automatic error recovery.\n";
        recovery_robot.automaticErrorRecovery();
        safe_controls::printCompactState(recovery_robot.readOnce());
      }
    } catch (const std::exception& recovery_error) {
      std::cerr << "automatic error recovery failed: " << recovery_error.what() << "\n";
    }
    return 1;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
