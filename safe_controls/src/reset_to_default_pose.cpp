#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <fstream>
#include <iostream>
#include <string>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include "safe_controls/safety.h"

namespace {

constexpr const char* kDefaultConfigPath = "safe_controls/config/franka_reset_default_q.txt";
constexpr double kMaxJointDelta = 2.5;
constexpr double kMaxJointVelocity = 0.22;
constexpr double kMinDurationSeconds = 3.0;
constexpr double kMaxDurationSeconds = 30.0;
constexpr std::array<double, 7> kJointLowerLimits{
    {-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973}};
constexpr std::array<double, 7> kJointUpperLimits{
    {2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973}};

std::array<double, 7> readTargetQ(const std::string& path) {
  std::ifstream input(path);
  if (!input) {
    throw std::runtime_error("failed to open reset config: " + path);
  }

  std::array<double, 7> q{};
  for (size_t i = 0; i < q.size(); ++i) {
    if (!(input >> q[i])) {
      throw std::runtime_error("reset config must contain 7 whitespace-separated joint values");
    }
  }
  return q;
}

void printQ(const std::string& label, const std::array<double, 7>& q) {
  std::cout << label << ": [";
  for (size_t i = 0; i < q.size(); ++i) {
    std::cout << q[i] << (i + 1 == q.size() ? "" : ", ");
  }
  std::cout << "]\n";
}

double maxAbsDelta(const std::array<double, 7>& a, const std::array<double, 7>& b) {
  double result = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    result = std::max(result, std::abs(a[i] - b[i]));
  }
  return result;
}

void validateTarget(const std::array<double, 7>& target) {
  for (size_t i = 0; i < target.size(); ++i) {
    if (target[i] < kJointLowerLimits[i] || target[i] > kJointUpperLimits[i]) {
      throw std::invalid_argument("reset target joint " + std::to_string(i + 1) +
                                  " is outside Franka joint limits");
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const std::string config_path = argc >= 3 ? argv[2] : kDefaultConfigPath;
    const std::array<double, 7> q_target = readTargetQ(config_path);
    validateTarget(q_target);

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    safe_controls::setConservativeBehavior(robot);

    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to reset while robot reports errors.\n";
      return 2;
    }

    const double max_delta = maxAbsDelta(before.q, q_target);
    if (max_delta > kMaxJointDelta) {
      std::cerr << "Refusing reset: max joint delta " << max_delta
                << " rad exceeds safety limit " << kMaxJointDelta << " rad.\n";
      return 2;
    }

    const double duration_seconds = std::clamp(
        max_delta * M_PI / (2.0 * kMaxJointVelocity), kMinDurationSeconds, kMaxDurationSeconds);
    printQ("reset target q", q_target);
    std::cout << "max joint delta: " << max_delta << " rad\n";
    std::cout << "planned duration: " << duration_seconds << " s\n";
    if (!safe_controls::requireTypedYes("reset to default joint pose")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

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
        q_cmd[i] = q_start[i] + (q_target[i] - q_start[i]) * blend;
      }

      franka::JointPositions output(q_cmd);
      if (elapsed >= duration_seconds) {
        std::cout << "\nFinished reset motion.\n";
        return franka::MotionFinished(output);
      }
      return output;
    });

    const franka::RobotState after = robot.readOnce();
    safe_controls::printCompactState(after);
    return safe_controls::stateHasErrors(after) ? 2 : 0;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
