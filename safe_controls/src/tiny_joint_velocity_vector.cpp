#include <algorithm>
#include <array>
#include <exception>
#include <iostream>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include "safe_controls/safety.h"

namespace {

std::array<double, 7> parseVelocityVector(int argc, char** argv) {
  if (argc < 9) {
    throw std::invalid_argument(
        "usage: tiny_joint_velocity_vector <robot_host> dq1 dq2 dq3 dq4 dq5 dq6 dq7 "
        "[duration_seconds]");
  }

  std::array<double, 7> dq{};
  for (size_t i = 0; i < dq.size(); ++i) {
    dq[i] = safe_controls::parseDouble(argv[2 + i], "dq" + std::to_string(i + 1));
  }
  return dq;
}

double maxAbs(const std::array<double, 7>& values) {
  double result = 0.0;
  for (double value : values) {
    result = std::max(result, std::abs(value));
  }
  return result;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const std::array<double, 7> dq_command = parseVelocityVector(argc, argv);
    const double duration_seconds =
        argc >= 10 ? safe_controls::parseDouble(argv[9], "duration_seconds") : 0.2;

    const double max_abs_velocity = maxAbs(dq_command);
    if (max_abs_velocity > 0.01) {
      throw std::invalid_argument("joint velocity absolute value must be <= 0.01 rad/s");
    }
    if (duration_seconds < 0.1 || duration_seconds > 1.0) {
      throw std::invalid_argument("duration_seconds must be in [0.1, 1.0]");
    }
    if (max_abs_velocity * duration_seconds > 0.005) {
      throw std::invalid_argument("max implied joint displacement must be <= 0.005 rad");
    }

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    safe_controls::setConservativeBehavior(robot);

    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to enter control while robot reports errors.\n";
      return 2;
    }

    std::cout << "Joint velocity command: [";
    for (size_t i = 0; i < dq_command.size(); ++i) {
      std::cout << dq_command[i] << (i + 1 == dq_command.size() ? "" : ", ");
    }
    std::cout << "] rad/s, duration: " << duration_seconds << " s\n";
    if (!safe_controls::requireTypedYes("tiny 7-joint velocity vector motion")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    double elapsed = 0.0;
    robot.control([&](const franka::RobotState&,
                      franka::Duration period) -> franka::JointVelocities {
      elapsed += period.toSec();

      if (elapsed >= duration_seconds) {
        std::cout << "\nFinished tiny vector velocity motion.\n";
        std::array<double, 7> stop{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        return franka::MotionFinished(franka::JointVelocities(stop));
      }
      return franka::JointVelocities(dq_command);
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
