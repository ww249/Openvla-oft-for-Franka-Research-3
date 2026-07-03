#include <algorithm>
#include <exception>
#include <iostream>

#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>

#include "safe_controls/safety.h"

namespace {

constexpr double kDefaultDeltaWidth = 0.002;
constexpr double kMaxAbsDeltaWidth = 0.010;
constexpr double kDefaultSpeed = 0.01;
constexpr double kMaxSpeed = 0.02;

void printGripperState(const franka::GripperState& state, const std::string& label) {
  std::cout << label << " width: " << state.width << " m\n";
  std::cout << label << " max_width: " << state.max_width << " m\n";
  std::cout << label << " is_grasped: " << std::boolalpha << state.is_grasped << "\n";
  std::cout << label << " temperature: " << state.temperature << " C\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 3) {
      throw std::invalid_argument(
          "usage: tiny_gripper_move <robot_host> <delta_width_m> [speed_m_per_s]\n"
          "example open 2 mm:  tiny_gripper_move 192.168.0.110 0.002\n"
          "example close 2 mm: tiny_gripper_move 192.168.0.110 -0.002");
    }

    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const double delta_width = safe_controls::parseDouble(argv[2], "delta_width_m");
    const double speed =
        argc >= 4 ? safe_controls::parseDouble(argv[3], "speed_m_per_s") : kDefaultSpeed;

    if (std::abs(delta_width) > kMaxAbsDeltaWidth) {
      throw std::invalid_argument("delta_width_m absolute value must be <= 0.010 m");
    }
    if (speed <= 0.0 || speed > kMaxSpeed) {
      throw std::invalid_argument("speed_m_per_s must be in (0.0, 0.02]");
    }

    franka::Gripper gripper(hostname);
    const franka::GripperState before = gripper.readOnce();
    printGripperState(before, "before");

    const double target_width =
        std::clamp(before.width + delta_width, 0.0, before.max_width);
    if (std::abs(target_width - before.width) < 1e-5) {
      std::cout << "Target is effectively current width after clamping; nothing to do.\n";
      return 0;
    }

    std::cout << "delta_width: " << delta_width << " m\n";
    std::cout << "target_width: " << target_width << " m\n";
    std::cout << "speed: " << speed << " m/s\n";
    if (!safe_controls::requireTypedYes("tiny gripper relative move")) {
      std::cerr << "Cancelled.\n";
      return 3;
    }

    const bool reached = gripper.move(target_width, speed);
    const franka::GripperState after = gripper.readOnce();
    printGripperState(after, "after");
    std::cout << "move_reached_target: " << std::boolalpha << reached << "\n";
    return reached ? 0 : 2;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
