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

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const int joint_index = argc >= 3 ? safe_controls::parseJointIndex(argv[2]) : 6;
    const double delta_rad =
        argc >= 4 ? safe_controls::parseDouble(argv[3], "delta_rad") : 0.01;
    const double duration_seconds =
        argc >= 5 ? safe_controls::parseDouble(argv[4], "duration_seconds") : 4.0;

    if (std::abs(delta_rad) > 0.05) {
      throw std::invalid_argument("delta_rad absolute value must be <= 0.05 rad");
    }
    if (duration_seconds < 2.0 || duration_seconds > 10.0) {
      throw std::invalid_argument("duration_seconds must be in [2, 10]");
    }

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    safe_controls::setConservativeBehavior(robot);

    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to enter control while robot reports errors.\n";
      return 2;
    }

    std::cout << "Joint: " << (joint_index + 1)
              << ", relative target: " << delta_rad << " rad"
              << ", duration: " << duration_seconds << " s\n";
    if (!safe_controls::requireTypedYes("tiny single-joint position motion")) {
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
      const double blend =
          0.5 - 0.5 * std::cos(M_PI * clamped_time / duration_seconds);
      q_cmd = q_start;
      q_cmd[joint_index] = q_start[joint_index] + delta_rad * blend;

      franka::JointPositions output(q_cmd);
      if (elapsed >= duration_seconds) {
        std::cout << "\nFinished tiny position motion.\n";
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
