#include <exception>
#include <iostream>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>

#include "safe_controls/safety.h"

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    franka::Gripper gripper(hostname);
    const franka::GripperState state = gripper.readOnce();

    std::cout << "width: " << state.width << " m\n";
    std::cout << "max_width: " << state.max_width << " m\n";
    std::cout << "is_grasped: " << std::boolalpha << state.is_grasped << "\n";
    std::cout << "temperature: " << state.temperature << " C\n";
    return 0;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
