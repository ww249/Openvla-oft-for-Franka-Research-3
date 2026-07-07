#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <iostream>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include "safe_controls/safety.h"

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;
constexpr double kDefaultToleranceDeg = 0.7;
constexpr double kMaxAngularSpeed = 0.08;
constexpr double kGain = 0.8;
constexpr double kMaxDurationSeconds = 12.0;
constexpr double kSettleSeconds = 0.4;

std::array<double, 3> toolZ(const franka::RobotState& state) {
  return {{state.O_T_EE[8], state.O_T_EE[9], state.O_T_EE[10]}};
}

double norm(const std::array<double, 3>& value) {
  return std::sqrt(value[0] * value[0] + value[1] * value[1] + value[2] * value[2]);
}

std::array<double, 3> cross(const std::array<double, 3>& a, const std::array<double, 3>& b) {
  return {{
      a[1] * b[2] - a[2] * b[1],
      a[2] * b[0] - a[0] * b[2],
      a[0] * b[1] - a[1] * b[0],
  }};
}

double toolZErrorRad(const franka::RobotState& state) {
  const auto z = toolZ(state);
  const std::array<double, 3> desired{{0.0, 0.0, -1.0}};
  const double dot = std::clamp(z[0] * desired[0] + z[1] * desired[1] + z[2] * desired[2],
                                -1.0,
                                1.0);
  return std::acos(dot);
}

void printPoseError(const franka::RobotState& state, const std::string& label) {
  const auto z = toolZ(state);
  std::cout << label << " tool_z_in_base: [" << z[0] << ", " << z[1] << ", " << z[2]
            << "]\n";
  std::cout << label << " tool_z angle vs base -Z: "
            << toolZErrorRad(state) * kRadToDeg << " deg\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const double tolerance_deg =
        argc >= 3 ? safe_controls::parseDouble(argv[2], "tolerance_deg") : kDefaultToleranceDeg;
    if (tolerance_deg <= 0.1 || tolerance_deg > 5.0) {
      throw std::invalid_argument("tolerance_deg must be in (0.1, 5.0]");
    }
    const double tolerance_rad = tolerance_deg / kRadToDeg;

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    safe_controls::setConservativeBehavior(robot);

    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    printPoseError(before, "before");
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to level while robot reports errors.\n";
      return 2;
    }
    if (toolZErrorRad(before) <= tolerance_rad) {
      std::cout << "Already level enough.\n";
      return 0;
    }

    if (!safe_controls::requireTypedYes("level tool Z axis to base -Z")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    double elapsed = 0.0;
    double settled = 0.0;
    std::array<double, 6> command{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

    robot.control([&](const franka::RobotState& state,
                      franka::Duration period) -> franka::CartesianVelocities {
      elapsed += period.toSec();
      const double error = toolZErrorRad(state);
      std::array<double, 6> target{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};

      if (error <= tolerance_rad) {
        settled += period.toSec();
      } else {
        settled = 0.0;
        const auto z = toolZ(state);
        const std::array<double, 3> desired{{0.0, 0.0, -1.0}};
        const auto axis = cross(z, desired);
        const double axis_norm = norm(axis);
        if (axis_norm > 1e-6) {
          const double speed = std::min(kGain * error, kMaxAngularSpeed);
          target[3] = axis[0] / axis_norm * speed;
          target[4] = axis[1] / axis_norm * speed;
          target[5] = axis[2] / axis_norm * speed;
        }
      }

      constexpr double kAngularAccel = 0.25;
      const double max_delta = kAngularAccel * period.toSec();
      for (size_t i = 3; i < 6; ++i) {
        const double delta = target[i] - command[i];
        if (delta > max_delta) {
          command[i] += max_delta;
        } else if (delta < -max_delta) {
          command[i] -= max_delta;
        } else {
          command[i] = target[i];
        }
      }

      if ((settled >= kSettleSeconds || elapsed >= kMaxDurationSeconds) &&
          std::abs(command[3]) < 1e-4 && std::abs(command[4]) < 1e-4 &&
          std::abs(command[5]) < 1e-4) {
        std::array<double, 6> stop{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        return franka::MotionFinished(franka::CartesianVelocities(stop));
      }
      return franka::CartesianVelocities(command);
    });

    const franka::RobotState after = robot.readOnce();
    printPoseError(after, "after");
    safe_controls::printCompactState(after);
    return safe_controls::stateHasErrors(after) ? 2 : 0;
  } catch (const franka::ControlException& e) {
    std::cerr << "libfranka control error: " << e.what() << "\n";
    return 1;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
