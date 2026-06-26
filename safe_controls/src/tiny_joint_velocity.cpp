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
    const double amplitude_rad =
        argc >= 4 ? safe_controls::parseDouble(argv[3], "amplitude_rad") : 0.02;
    const double duration_seconds =
        argc >= 5 ? safe_controls::parseDouble(argv[4], "duration_seconds") : 4.0;

    if (std::abs(amplitude_rad) > 0.05) {
      throw std::invalid_argument("amplitude_rad absolute value must be <= 0.05 rad");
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
              << ", max displacement: " << amplitude_rad << " rad"
              << ", duration: " << duration_seconds << " s\n";
    if (!safe_controls::requireTypedYes("tiny single-joint velocity motion")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    double elapsed = 0.0;
    robot.control([&](const franka::RobotState&,
                      franka::Duration period) -> franka::JointVelocities {
      elapsed += period.toSec();

      std::array<double, 7> dq_cmd{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
      if (elapsed < duration_seconds) {
        dq_cmd[joint_index] =
            amplitude_rad * M_PI / duration_seconds *
            std::sin(2.0 * M_PI * elapsed / duration_seconds);
      }

      franka::JointVelocities output(dq_cmd);
      if (elapsed >= duration_seconds) {
        std::cout << "\nFinished tiny velocity motion.\n";
        std::array<double, 7> stop{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        return franka::MotionFinished(franka::JointVelocities(stop));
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
