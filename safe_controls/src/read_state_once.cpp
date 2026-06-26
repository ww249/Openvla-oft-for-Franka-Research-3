#include <exception>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>

#include "safe_controls/safety.h"

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    franka::Robot robot(hostname);
    const franka::RobotState state = robot.readOnce();
    safe_controls::printCompactState(state);
    return safe_controls::stateHasErrors(state) ? 2 : 0;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
