#pragma once

#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>

#include <franka/exception.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

namespace safe_controls {

inline constexpr const char* kDefaultRobotHostname = "192.168.0.110";

inline std::string robotHostname(int argc, char** argv) {
  if (argc >= 2) {
    return argv[1];
  }
  return kDefaultRobotHostname;
}

inline bool requireTypedYes(const std::string& action) {
  std::cout << "\nAbout to run: " << action << "\n"
            << "Confirm all are true:\n"
            << "  - Franka Desk is Ready and FCI is active\n"
            << "  - robot workspace is clear\n"
            << "  - emergency stop is reachable\n"
            << "Type Y to continue: ";

  std::string confirmation;
  std::cin >> confirmation;
  return confirmation == "Y";
}

inline void setConservativeBehavior(franka::Robot& robot) {
  robot.setCollisionBehavior(
      {{15.0, 15.0, 15.0, 15.0, 12.0, 12.0, 12.0}},
      {{15.0, 15.0, 15.0, 15.0, 12.0, 12.0, 12.0}},
      {{8.0, 8.0, 8.0, 8.0, 6.0, 6.0, 6.0}},
      {{8.0, 8.0, 8.0, 8.0, 6.0, 6.0, 6.0}},
      {{15.0, 15.0, 15.0, 12.0, 12.0, 12.0}},
      {{15.0, 15.0, 15.0, 12.0, 12.0, 12.0}},
      {{10.0, 10.0, 10.0, 8.0, 8.0, 8.0}},
      {{10.0, 10.0, 10.0, 8.0, 8.0, 8.0}});
  robot.setJointImpedance({{2500.0, 2500.0, 2500.0, 2000.0, 2000.0, 1500.0, 1500.0}});
  robot.setCartesianImpedance({{2500.0, 2500.0, 2500.0, 250.0, 250.0, 250.0}});
}

inline bool stateHasErrors(const franka::RobotState& state) {
  return static_cast<bool>(state.current_errors) || static_cast<bool>(state.last_motion_errors);
}

inline void printCompactState(const franka::RobotState& state) {
  std::cout << "robot_mode: " << state.robot_mode << "\n";
  std::cout << "q: [";
  for (size_t i = 0; i < state.q.size(); ++i) {
    std::cout << state.q[i] << (i + 1 == state.q.size() ? "" : ", ");
  }
  std::cout << "]\n";
  std::cout << "current_errors: " << state.current_errors << "\n";
  std::cout << "last_motion_errors: " << state.last_motion_errors << "\n";
}

inline int parseJointIndex(const char* value) {
  char* end = nullptr;
  long parsed = std::strtol(value, &end, 10);
  if (end == value || *end != '\0' || parsed < 1 || parsed > 7) {
    throw std::invalid_argument("joint index must be an integer from 1 to 7");
  }
  return static_cast<int>(parsed - 1);
}

inline double parseDouble(const char* value, const std::string& name) {
  char* end = nullptr;
  double parsed = std::strtod(value, &end);
  if (end == value || *end != '\0' || !std::isfinite(parsed)) {
    throw std::invalid_argument(name + " must be a finite number");
  }
  return parsed;
}

}  // namespace safe_controls
