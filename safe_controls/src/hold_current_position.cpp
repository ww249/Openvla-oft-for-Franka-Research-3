#include <array>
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
    const double hold_seconds =
        argc >= 3 ? safe_controls::parseDouble(argv[2], "hold_seconds") : 3.0;
    if (hold_seconds <= 0.0 || hold_seconds > 10.0) {
      throw std::invalid_argument("hold_seconds must be in (0, 10]");
    }

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    safe_controls::setConservativeBehavior(robot);

    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to enter control while robot reports errors.\n";
      return 2;
    }
    if (!safe_controls::requireTypedYes("hold current joint position")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    std::array<double, 7> q_hold{};
    double elapsed = 0.0;
    bool initialized = false;

    robot.control([&](const franka::RobotState& state,
                      franka::Duration period) -> franka::JointPositions {
      elapsed += period.toSec();
      if (!initialized) {
        q_hold = state.q_d;
        initialized = true;
      }

      franka::JointPositions output(q_hold);
      if (elapsed >= hold_seconds) {
        std::cout << "\nFinished hold.\n";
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
