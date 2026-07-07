#include <exception>
#include <iostream>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>

#include "safe_controls/safety.h"

namespace {

void printGripperState(const franka::GripperState& state, const std::string& label) {
  std::cout << label << " width: " << state.width << " m\n";
  std::cout << label << " max_width: " << state.max_width << " m\n";
  std::cout << label << " is_grasped: " << std::boolalpha << state.is_grasped << "\n";
  std::cout << label << " temperature: " << state.temperature << " C\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    franka::Gripper gripper(hostname);

    const franka::GripperState before = gripper.readOnce();
    printGripperState(before, "before");
    if (!safe_controls::requireTypedYes("Franka Hand homing")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    const bool homed = gripper.homing();
    const franka::GripperState after = gripper.readOnce();
    printGripperState(after, "after");
    std::cout << "homing_success: " << std::boolalpha << homed << "\n";
    return homed && after.max_width > 0.0 ? 0 : 2;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
