#include <exception>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "safe_controls/safety.h"

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (!safe_controls::stateHasErrors(before)) {
      std::cout << "No robot errors to recover.\n";
      return 0;
    }
    std::cout << "Attempting automatic error recovery.\n";
    robot.automaticErrorRecovery();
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
