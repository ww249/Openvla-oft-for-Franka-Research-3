#include <array>
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <exception>
#include <cmath>
#include <fstream>
#include <iostream>
#include <mutex>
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
constexpr double kMaxLinearAcceleration = 0.35;
constexpr double kDefaultAngularVelocity = 0.20;
constexpr double kMaxAngularVelocity = 0.50;
constexpr double kMaxAngularAcceleration = 0.7;
constexpr double kStopVelocityEpsilon = 1e-4;
constexpr double kStopSettleSeconds = 0.35;
constexpr double kCarryVelocityScale = 1.0;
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
constexpr double kStateLogPeriodSeconds = 1.0 / 100.0;
constexpr int64_t kDefaultWatchdogMs = 120;
constexpr int64_t kMinWatchdogMs = 50;
constexpr int64_t kMaxWatchdogMs = 500;
constexpr const char* kDefaultInputDevice =
    "/dev/input/by-path/platform-i8042-serio-0-event-kbd";
constexpr const char* kDefaultResetConfigPath =
    "safe_controls/config/franka_reset_default_q.txt";
constexpr double kResetSkipThreshold = 0.005;
constexpr double kResetMaxJointDelta = 2.5;
constexpr double kResetMaxJointVelocity = 0.22;
constexpr double kResetMinDurationSeconds = 3.0;
constexpr double kResetMaxDurationSeconds = 30.0;
constexpr double kWristRollRotationGuardAbsQ7 = 2.85;
constexpr std::array<double, 7> kJointLowerLimits{
    {-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973}};
constexpr std::array<double, 7> kJointUpperLimits{
    {2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973}};

int64_t monotonicMilliseconds() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
}

double epochSeconds() {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}

template <typename Array>
void writeArray(std::ostream& out, const Array& values) {
  out << '[';
  for (size_t i = 0; i < values.size(); ++i) {
    if (i != 0) {
      out << ',';
    }
    out << values[i];
  }
  out << ']';
}

class StateJsonlWriter {
 public:
  explicit StateJsonlWriter(const std::string& path) {
    if (path.empty()) {
      return;
    }
    out_.open(path, std::ios::out | std::ios::trunc);
    if (!out_) {
      throw std::runtime_error("failed to open state jsonl path: " + path);
    }
    out_.setf(std::ios::fixed);
    out_.precision(9);
    std::cout << "State JSONL: " << path << " at " << (1.0 / kStateLogPeriodSeconds)
              << " Hz\n";
    writer_thread_ = std::thread([this]() { writerLoop(); });
  }

  StateJsonlWriter(const StateJsonlWriter&) = delete;
  StateJsonlWriter& operator=(const StateJsonlWriter&) = delete;

  ~StateJsonlWriter() {
    stop_.store(true);
    if (writer_thread_.joinable()) {
      writer_thread_.join();
    }
    writeLatestIfDirty();
  }

  void maybeWrite(const franka::RobotState& state,
                  const std::array<double, 6>& command,
                  double gripper_action,
                  double gripper_width,
                  bool gripper_grasped,
                  bool carrying_object,
                  double period_sec) {
    if (!out_) {
      return;
    }
    elapsed_ += period_sec;
    if (elapsed_ < kStateLogPeriodSeconds) {
      return;
    }
    elapsed_ = 0.0;

    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
      return;
    }
    latest_ = Snapshot{
        epochSeconds(),
        state.q,
        state.dq,
        state.O_T_EE,
        command,
        gripper_action,
        gripper_width,
        gripper_grasped,
        carrying_object,
    };
    dirty_ = true;
  }

 private:
  struct Snapshot {
    double stamp{0.0};
    std::array<double, 7> q{};
    std::array<double, 7> dq{};
    std::array<double, 16> O_T_EE{};
    std::array<double, 6> command{};
    double gripper_action{0.0};
    double gripper_width{0.0};
    bool gripper_grasped{false};
    bool carrying_object{false};
  };

  void writerLoop() {
    while (!stop_.load()) {
      std::this_thread::sleep_for(std::chrono::duration<double>(kStateLogPeriodSeconds));
      writeLatestIfDirty();
    }
  }

  void writeLatestIfDirty() {
    if (!out_) {
      return;
    }
    Snapshot snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!dirty_) {
        return;
      }
      snapshot = latest_;
      dirty_ = false;
    }

    out_ << "{\"stamp\":" << snapshot.stamp << ",\"q\":";
    writeArray(out_, snapshot.q);
    out_ << ",\"dq\":";
    writeArray(out_, snapshot.dq);
    out_ << ",\"O_T_EE\":";
    writeArray(out_, snapshot.O_T_EE);
    out_ << ",\"cartesian_velocity_command\":";
    writeArray(out_, snapshot.command);
    out_ << ",\"gripper_action\":" << snapshot.gripper_action << ",\"action_command\":[";
    for (size_t i = 0; i < snapshot.command.size(); ++i) {
      if (i != 0) {
        out_ << ',';
      }
      out_ << snapshot.command[i];
    }
    out_ << ',' << snapshot.gripper_action << ']';
    out_ << ",\"gripper_width\":" << snapshot.gripper_width
         << ",\"gripper_is_grasped\":" << (snapshot.gripper_grasped ? "true" : "false")
         << ",\"carrying_object\":" << (snapshot.carrying_object ? "true" : "false") << "}\n";
  }

  std::ofstream out_;
  double elapsed_{0.0};
  std::mutex mutex_;
  Snapshot latest_;
  bool dirty_{false};
  std::atomic<bool> stop_{false};
  std::thread writer_thread_;
};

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
            << "  w/s    -X / +X\n"
            << "  a/d    -Y / +Y\n"
            << "  r/f    +Z up / -Z down\n"
            << "  j/l    rotate gripper around its own tool Z axis\n"
            << "  [/]    close / open gripper by one small step\n"
            << "  h      home gripper if max_width is invalid\n"
            << "  g      grasp object and hold\n"
            << "  o      fully open gripper\n"
            << "  t      safe lift +Z by " << kSafeLiftDistance << " m\n"
            << "  v      stop manual control and hand over to VLA policy\n"
            << "  p      stop Cartesian control, reset to default joint pose, then continue\n"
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
            << "Angular velocity: " << kDefaultAngularVelocity
            << " rad/s around the gripper tool Z axis.\n";
}

void runGripperStep(franka::Gripper& gripper, double delta_width) {
  const franka::GripperState before = gripper.readOnce();
  if (before.max_width <= 0.0) {
    throw std::runtime_error("gripper max_width is invalid; press h to home the gripper first");
  }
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
    throw std::runtime_error("gripper max_width is invalid; press h to home the gripper first");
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
  if (before.max_width <= 0.0) {
    throw std::runtime_error("gripper max_width is invalid; press h to home the gripper first");
  }
  const bool reached = gripper.move(before.max_width, kDefaultGripperSpeed);
  const franka::GripperState after = gripper.readOnce();
  std::cout << "open command width " << before.width << " -> " << after.width
            << " m, reached=" << std::boolalpha << reached
            << ", is_grasped=" << after.is_grasped << "\n";
  return reached;
}

bool runGripperHoming(franka::Gripper& gripper) {
  const franka::GripperState before = gripper.readOnce();
  std::cout << "homing gripper, before width=" << before.width
            << " m, max_width=" << before.max_width << " m\n";
  const bool homed = gripper.homing();
  const franka::GripperState after = gripper.readOnce();
  std::cout << "homing result=" << std::boolalpha << homed
            << ", width=" << after.width
            << " m, max_width=" << after.max_width
            << " m, is_grasped=" << after.is_grasped << "\n";
  return homed && after.max_width > 0.0;
}

bool keyToAxisDirection(char key, size_t& axis, int& direction) {
  if (key == 'w' || key == 's') {
    axis = 0;
    direction = key == 'w' ? -1 : 1;
    return true;
  }
  if (key == 'a' || key == 'd') {
    axis = 1;
    direction = key == 'a' ? -1 : 1;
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
      direction = -1;
      return true;
    case KEY_S:
      axis = 0;
      direction = 1;
      return true;
    case KEY_A:
      axis = 1;
      direction = -1;
      return true;
    case KEY_D:
      axis = 1;
      direction = 1;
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

bool keyToRotationDirection(char key, int& direction) {
  if (key == 'j' || key == 'l') {
    direction = key == 'l' ? 1 : -1;
    return true;
  }
  return false;
}

bool codeToRotationDirection(uint16_t code, int& direction) {
  switch (code) {
    case KEY_J:
      direction = -1;
      return true;
    case KEY_L:
      direction = 1;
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

bool wristRollRotationAllowed(const franka::RobotState& state) {
  return std::abs(state.q[6]) < kWristRollRotationGuardAbsQ7;
}

std::array<double, 7> readResetTarget(const std::string& path) {
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("failed to open reset config: " + path);
  }

  std::array<double, 7> target{};
  for (size_t i = 0; i < target.size(); ++i) {
    if (!(input >> target[i])) {
      throw std::runtime_error("reset config must contain 7 whitespace-separated joint values");
    }
    if (target[i] < kJointLowerLimits[i] || target[i] > kJointUpperLimits[i]) {
      throw std::invalid_argument("reset target joint " + std::to_string(i + 1) +
                                  " is outside Franka joint limits");
    }
  }
  return target;
}

double maxAbsJointDelta(const std::array<double, 7>& a, const std::array<double, 7>& b) {
  double result = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    result = std::max(result, std::abs(a[i] - b[i]));
  }
  return result;
}

void printJointArray(const std::string& label, const std::array<double, 7>& values) {
  std::cout << label << ": [";
  for (size_t i = 0; i < values.size(); ++i) {
    std::cout << values[i] << (i + 1 == values.size() ? "" : ", ");
  }
  std::cout << "]\n";
}

void resetToDefaultPoseIfNeeded(franka::Robot& robot, const std::string& reset_config_path) {
  if (reset_config_path.empty()) {
    std::cout << "Startup reset disabled.\n";
    return;
  }

  const std::array<double, 7> target = readResetTarget(reset_config_path);
  const franka::RobotState before = robot.readOnce();
  if (safe_controls::stateHasErrors(before)) {
    throw std::runtime_error("refusing startup reset while robot reports errors");
  }

  const double max_delta = maxAbsJointDelta(before.q, target);
  printJointArray("startup reset target q", target);
  std::cout << "startup reset max joint delta: " << max_delta << " rad\n";
  if (max_delta < kResetSkipThreshold) {
    std::cout << "Already near reset pose; skipping startup reset.\n";
    return;
  }
  if (max_delta > kResetMaxJointDelta) {
    throw std::runtime_error("startup reset refused: max joint delta exceeds safety limit");
  }

  const double duration_seconds = std::clamp(
      max_delta * M_PI / (2.0 * kResetMaxJointVelocity),
      kResetMinDurationSeconds,
      kResetMaxDurationSeconds);
  std::cout << "Startup reset running without typed confirmation, duration "
            << duration_seconds << " s.\n";

  std::array<double, 7> q_start{};
  std::array<double, 7> q_cmd{};
  bool initialized = false;
  double elapsed = 0.0;

  robot.control([&](const franka::RobotState& state,
                    franka::Duration period) -> franka::JointPositions {
    elapsed += period.toSec();
    if (!initialized) {
      q_start = state.q_d;
      q_cmd = q_start;
      initialized = true;
    }

    const double clamped_time = std::min(elapsed, duration_seconds);
    const double blend = 0.5 - 0.5 * std::cos(M_PI * clamped_time / duration_seconds);
    for (size_t i = 0; i < q_cmd.size(); ++i) {
      q_cmd[i] = q_start[i] + (target[i] - q_start[i]) * blend;
    }

    franka::JointPositions output(q_cmd);
    if (elapsed >= duration_seconds) {
      std::cout << "\nStartup reset finished.\n";
      return franka::MotionFinished(output);
    }
    return output;
  });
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
    const std::string state_jsonl_path = argc >= 7 ? argv[6] : "";
    std::string reset_config_path =
        argc >= 8 ? std::string(argv[7]) : std::string(kDefaultResetConfigPath);
    if (reset_config_path == "none") {
      reset_config_path.clear();
    }
    if (velocity <= 0.0 || velocity > kMaxLinearVelocity) {
      throw std::invalid_argument("linear_velocity_m_per_s must be in (0.0, 0.15]");
    }
    if (kDefaultAngularVelocity <= 0.0 || kDefaultAngularVelocity > kMaxAngularVelocity) {
      throw std::invalid_argument("internal angular velocity must be in (0.0, 0.50]");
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
    safe_controls::setConservativeBehavior(robot);
    if (payload_mass > 0.0) {
      robot.setLoad(
          payload_mass,
          {{0.0, 0.0, 0.04}},
          {{0.0001, 0.0, 0.0, 0.0, 0.0001, 0.0, 0.0, 0.0, 0.0001}});
    }

    const franka::RobotState before_reset = robot.readOnce();
    safe_controls::printCompactState(before_reset);
    if (safe_controls::stateHasErrors(before_reset)) {
      std::cerr << "Refusing to start while robot reports errors.\n";
      return 2;
    }
    std::cout << "Startup reset is not automatic. Press p during keyboard control to reset.\n";

    franka::Gripper gripper(hostname);
    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to enter Cartesian control while robot reports errors.\n";
      return 2;
    }
    std::cout << "O_T_EE translation: [" << before.O_T_EE[12] << ", " << before.O_T_EE[13]
              << ", " << before.O_T_EE[14] << "] m\n";
    const franka::GripperState gripper_before = gripper.readOnce();
    std::atomic<double> gripper_width{gripper_before.width};
    std::atomic<bool> gripper_is_grasped{gripper_before.is_grasped};
    std::cout << "gripper width: " << gripper_before.width << " m, max_width: "
              << gripper_before.max_width << " m, is_grasped: " << std::boolalpha
              << gripper_before.is_grasped << "\n";
    StateJsonlWriter state_writer(state_jsonl_path);
    std::cout << "\nStarting FCI keyboard Cartesian velocity control without typed confirmation.\n"
              << "Keep the workspace clear and keep the emergency stop reachable.\n";

    printHelp(velocity, watchdog_ms, payload_mass, input_device);
    RawTerminal terminal;
    std::array<std::atomic<int>, 3> active_direction{};
    std::array<std::atomic<int64_t>, 3> last_command_ms{};
    for (size_t i = 0; i < active_direction.size(); ++i) {
      active_direction[i].store(0);
      last_command_ms[i].store(0);
    }
    std::atomic<int> active_rotation_direction{0};
    std::atomic<int64_t> last_rotation_command_ms{0};
    std::atomic<bool> keep_running{true};
    std::atomic<bool> running{true};
    std::atomic<bool> reset_requested{false};
    std::atomic<bool> vla_requested{false};
    std::atomic<bool> carrying_object{false};
    std::atomic<bool> lift_requested{false};
    std::atomic<bool> latched_mode{false};
    std::atomic<bool> evdev_mode_active{false};
    std::atomic<bool> gripper_busy{false};
    std::atomic<double> gripper_action{0.0};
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
          [&gripper,
           &gripper_busy,
           &carrying_object,
           &lift_requested,
           &gripper_width,
           &gripper_is_grasped,
           &gripper_action,
           key]() {
        try {
          if (key == '[' || key == ']') {
            const double delta_width = key == '[' ? -kDefaultGripperStep : kDefaultGripperStep;
            gripper_action.store(key == '[' ? -1.0 : 1.0);
            runGripperStep(gripper, delta_width);
          } else if (key == 'g') {
            gripper_action.store(-1.0);
            const bool grasped = runGripperGrasp(gripper);
            carrying_object.store(grasped);
            if (grasped) {
              lift_requested.store(true);
            }
          } else if (key == 'h') {
            gripper_action.store(0.0);
            if (runGripperHoming(gripper)) {
              carrying_object.store(false);
            }
          } else {
            gripper_action.store(1.0);
            if (runGripperOpen(gripper)) {
              carrying_object.store(false);
            }
          }
          const franka::GripperState current = gripper.readOnce();
          gripper_width.store(current.width);
          gripper_is_grasped.store(current.is_grasped);
        } catch (const franka::Exception& e) {
          std::cerr << "gripper libfranka error: " << e.what() << "\n";
        } catch (const std::exception& e) {
          std::cerr << "gripper error: " << e.what() << "\n";
        }
        gripper_action.store(0.0);
        gripper_busy.store(false);
      });
    };

    auto handleTerminalKey = [&](char key) {
        if (key == 'q') {
          keep_running.store(false);
          running.store(false);
        } else if (key == 'v') {
          vla_requested.store(true);
          keep_running.store(false);
          running.store(false);
          std::cout << "VLA handover requested; stopping manual Cartesian control first\n";
        } else if (key == 'p') {
          reset_requested.store(true);
          running.store(false);
          std::cout << "reset requested; stopping Cartesian control first\n";
        } else if (key == 'm') {
          const bool enabled = !latched_mode.load();
          latched_mode.store(enabled);
          for (auto& direction : active_direction) {
            direction.store(0);
          }
          active_rotation_direction.store(0);
          std::cout << (enabled ? "latched multi-axis mode on\n" : "latched multi-axis mode off\n");
        } else if (key == ' ') {
          for (auto& direction : active_direction) {
            direction.store(0);
          }
          active_rotation_direction.store(0);
          std::cout << "Cartesian motion stopped\n";
        } else if (key == 'w' || key == 's' || key == 'a' || key == 'd' || key == 'r' ||
                   key == 'f') {
          if (key == 'w' || key == 's') {
            active_direction[0].store(key == 'w' ? -1 : 1);
            last_command_ms[0].store(monotonicMilliseconds());
          } else if (key == 'a' || key == 'd') {
            active_direction[1].store(key == 'a' ? -1 : 1);
            last_command_ms[1].store(monotonicMilliseconds());
          } else {
            active_direction[2].store(key == 'r' ? 1 : -1);
            last_command_ms[2].store(monotonicMilliseconds());
          }
          if (latched_mode.load()) {
            for (auto& last_ms : last_command_ms) {
              last_ms.store(monotonicMilliseconds());
            }
            last_rotation_command_ms.store(monotonicMilliseconds());
          }
        } else if (key == 'j' || key == 'l') {
          int direction = 0;
          if (keyToRotationDirection(key, direction)) {
            active_rotation_direction.store(direction);
            last_rotation_command_ms.store(monotonicMilliseconds());
          }
        } else if (key == 't') {
          lift_requested.store(true);
        } else if (key == '[' || key == ']' || key == 'g' || key == 'o' || key == 'h') {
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
      if (codeToRotationDirection(code, direction)) {
        if (value == 1) {
          active_rotation_direction.store(direction);
          last_rotation_command_ms.store(monotonicMilliseconds());
        } else if (value == 0 && active_rotation_direction.load() == direction) {
          active_rotation_direction.store(0);
        }
        return;
      }
      if (value != 1) {
        return;
      }
      if (code == KEY_Q) {
        keep_running.store(false);
        running.store(false);
      } else if (code == KEY_V) {
        vla_requested.store(true);
        keep_running.store(false);
        running.store(false);
        std::cout << "VLA handover requested; stopping manual Cartesian control first\n";
      } else if (code == KEY_P) {
        reset_requested.store(true);
        running.store(false);
        std::cout << "reset requested; stopping Cartesian control first\n";
      } else if (code == KEY_SPACE) {
        for (auto& direction_ref : active_direction) {
          direction_ref.store(0);
        }
        active_rotation_direction.store(0);
        std::cout << "Cartesian motion stopped\n";
      } else if (code == KEY_T) {
        lift_requested.store(true);
      } else if (code == KEY_G) {
        startGripperCommand('g');
      } else if (code == KEY_H) {
        startGripperCommand('h');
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
          while (keep_running.load()) {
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

      while (keep_running.load()) {
        const char key = terminal.readKey();
        if (key == 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
          continue;
        }
        handleTerminalKey(key);
      }
    });
    std::thread terminal_drain_thread([&]() {
      while (keep_running.load() && drain_terminal.load()) {
        terminal.readKey();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    });

    try {
      while (keep_running.load()) {
        running.store(true);
        reset_requested.store(false);
        for (auto& direction : active_direction) {
          direction.store(0);
        }
        for (auto& last_ms : last_command_ms) {
          last_ms.store(0);
        }
        active_rotation_direction.store(0);
        last_rotation_command_ms.store(0);
        lift_requested.store(false);
        latched_mode.store(false);
        std::array<double, 6> command{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        bool lift_active = false;
    bool lift_settling = false;
    double lift_start_z = 0.0;
    double lift_settle_elapsed = 0.0;
    double stop_settle_elapsed = 0.0;
        bool rotation_guard_warned = false;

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
            active_rotation_direction.store(0);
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
                std::abs(command[2]) <= kStopVelocityEpsilon &&
                std::abs(command[3]) <= kStopVelocityEpsilon &&
                std::abs(command[4]) <= kStopVelocityEpsilon &&
                std::abs(command[5]) <= kStopVelocityEpsilon;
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
            const int rotation_direction = active_rotation_direction.load();
            const int64_t rotation_age_ms = now_ms - last_rotation_command_ms.load();
            if (rotation_direction != 0 &&
                (evdev_mode_active.load() || latched_mode.load() ||
                 rotation_age_ms <= watchdog_ms)) {
              if (wristRollRotationAllowed(state)) {
                rotation_guard_warned = false;
                const double angular_velocity =
                    kDefaultAngularVelocity * (carrying_object.load() ? kCarryVelocityScale : 1.0);
                target[3] = state.O_T_EE[8] * angular_velocity * rotation_direction;
                target[4] = state.O_T_EE[9] * angular_velocity * rotation_direction;
                target[5] = state.O_T_EE[10] * angular_velocity * rotation_direction;
              } else {
                active_rotation_direction.store(0);
                if (!rotation_guard_warned) {
                  std::cerr << "rotation ignored: joint 7 near wrist limit, q7=" << state.q[6]
                            << ". Press p to reset before rotating gripper.\n";
                  rotation_guard_warned = true;
                }
              }
            } else if (!evdev_mode_active.load() && !latched_mode.load() &&
                       rotation_age_ms > watchdog_ms) {
              active_rotation_direction.store(0);
            }
          }
        } else {
          lift_active = false;
          for (auto& direction : active_direction) {
            direction.store(0);
          }
          active_rotation_direction.store(0);
        }

        for (size_t i = 0; i < 3; ++i) {
          const double max_delta = kMaxLinearAcceleration * period.toSec();
          const double delta = target[i] - command[i];
          if (delta > max_delta) {
            command[i] += max_delta;
          } else if (delta < -max_delta) {
            command[i] -= max_delta;
          } else {
            command[i] = target[i];
          }
        }
        for (size_t i = 3; i < 6; ++i) {
          const double max_delta = kMaxAngularAcceleration * period.toSec();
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
            std::abs(command[2]) <= kStopVelocityEpsilon &&
            std::abs(command[3]) <= kStopVelocityEpsilon &&
            std::abs(command[4]) <= kStopVelocityEpsilon &&
            std::abs(command[5]) <= kStopVelocityEpsilon) {
          stop_settle_elapsed += period.toSec();
          if (stop_settle_elapsed >= kStopSettleSeconds) {
            std::array<double, 6> stop{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
            return franka::MotionFinished(franka::CartesianVelocities(stop));
          }
        } else {
          stop_settle_elapsed = 0.0;
        }
        state_writer.maybeWrite(state,
                                command,
                                gripper_action.load(),
                                gripper_width.load(),
                                gripper_is_grasped.load(),
                                carrying_object.load(),
                                period.toSec());
        return franka::CartesianVelocities(command);
        });

        if (reset_requested.load() && keep_running.load()) {
          if (gripper_thread.joinable()) {
            gripper_thread.join();
          }
          try {
            std::cout << "Running reset to default pose.\n";
            resetToDefaultPoseIfNeeded(robot, reset_config_path);
            const franka::RobotState after_reset = robot.readOnce();
            safe_controls::printCompactState(after_reset);
            std::cout << "Reset finished. Keyboard control is active again.\n";
          } catch (const franka::Exception& e) {
            std::cerr << "reset libfranka error: " << e.what() << "\n";
            std::cerr << "Reset failed. Keyboard control is active again.\n";
          } catch (const std::exception& e) {
            std::cerr << "reset error: " << e.what() << "\n";
            std::cerr << "Reset failed. Keyboard control is active again.\n";
          }
          reset_requested.store(false);
          continue;
        }

        break;
      }
    } catch (...) {
      running.store(false);
      keep_running.store(false);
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
    keep_running.store(false);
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
    if (!vla_requested.load()) {
      try {
        std::cout << "Opening gripper before exit.\n";
        runGripperOpen(gripper);
        carrying_object.store(false);
      } catch (const franka::Exception& e) {
        std::cerr << "gripper open-before-exit libfranka error: " << e.what() << "\n";
      } catch (const std::exception& e) {
        std::cerr << "gripper open-before-exit error: " << e.what() << "\n";
      }
    } else {
      std::cout << "Keeping gripper state for VLA handover.\n";
    }

    const franka::RobotState after = robot.readOnce();
    const franka::GripperState gripper_after = gripper.readOnce();
    std::cout << "Exiting Cartesian keyboard control.\n";
    safe_controls::printCompactState(after);
    std::cout << "O_T_EE translation: [" << after.O_T_EE[12] << ", " << after.O_T_EE[13]
              << ", " << after.O_T_EE[14] << "] m\n";
    std::cout << "gripper width: " << gripper_after.width << " m, is_grasped: "
              << std::boolalpha << gripper_after.is_grasped << "\n";
    if (vla_requested.load()) {
      return 20;
    }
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
