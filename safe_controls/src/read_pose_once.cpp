#include <array>
#include <cmath>
#include <exception>
#include <iostream>

#include <franka/exception.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include "safe_controls/safety.h"

namespace {

constexpr double kRadToDeg = 180.0 / M_PI;

double norm3(double x, double y, double z) {
  return std::sqrt(x * x + y * y + z * z);
}

double angleBetween(double ax, double ay, double az, double bx, double by, double bz) {
  const double denom = norm3(ax, ay, az) * norm3(bx, by, bz);
  if (denom <= 0.0) {
    return 0.0;
  }
  const double dot = std::clamp((ax * bx + ay * by + az * bz) / denom, -1.0, 1.0);
  return std::acos(dot);
}

void printAxis(const char* label, const std::array<double, 16>& transform, int column) {
  const double x = transform[4 * column + 0];
  const double y = transform[4 * column + 1];
  const double z = transform[4 * column + 2];
  std::cout << label << ": [" << x << ", " << y << ", " << z << "]\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    const franka::RobotState state = robot.readOnce();
    safe_controls::printCompactState(state);

    const auto& t = state.O_T_EE;
    std::cout << "translation: [" << t[12] << ", " << t[13] << ", " << t[14] << "] m\n";
    printAxis("tool_x_in_base", t, 0);
    printAxis("tool_y_in_base", t, 1);
    printAxis("tool_z_in_base", t, 2);

    const double tool_z_vs_down =
        angleBetween(t[8], t[9], t[10], 0.0, 0.0, -1.0) * kRadToDeg;
    const double tool_z_vs_up =
        angleBetween(t[8], t[9], t[10], 0.0, 0.0, 1.0) * kRadToDeg;
    const double tool_x_vs_horizontal =
        std::abs(std::asin(std::clamp(t[2], -1.0, 1.0))) * kRadToDeg;
    const double tool_y_vs_horizontal =
        std::abs(std::asin(std::clamp(t[6], -1.0, 1.0))) * kRadToDeg;

    std::cout << "tool_z angle vs base -Z: " << tool_z_vs_down << " deg\n";
    std::cout << "tool_z angle vs base +Z: " << tool_z_vs_up << " deg\n";
    std::cout << "tool_x vertical tilt from horizontal: " << tool_x_vs_horizontal << " deg\n";
    std::cout << "tool_y vertical tilt from horizontal: " << tool_y_vs_horizontal << " deg\n";
    return safe_controls::stateHasErrors(state) ? 2 : 0;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
