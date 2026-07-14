#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#include <franka/control_types.h>
#include <franka/duration.h>
#include <franka/exception.h>
#include <franka/gripper.h>
#include <franka/gripper_state.h>
#include <franka/robot.h>
#include <franka/robot_state.h>

#include "safe_controls/safety.h"

namespace {

constexpr double kMaxLinearVelocity = 0.12;
constexpr double kMaxAngularVelocity = 0.45;
constexpr double kMaxLinearAcceleration = 0.45;
constexpr double kMaxAngularAcceleration = 1.2;
constexpr int64_t kWatchdogMs = 300;
constexpr double kGripperSpeed = 0.04;
constexpr double kGraspSpeed = 0.04;
constexpr double kGraspForce = 30.0;
constexpr double kGraspEpsilonInner = 0.005;
constexpr double kGraspEpsilonOuter = 0.005;

int64_t monotonicMilliseconds() {
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return std::chrono::duration_cast<std::chrono::milliseconds>(now).count();
}

double clamp(double value, double limit) {
  return std::max(-limit, std::min(limit, value));
}

bool parseCommandLine(const std::string& line, std::array<double, 7>& command) {
  std::istringstream stream(line);
  for (double& value : command) {
    if (!(stream >> value) || !std::isfinite(value)) {
      return false;
    }
  }
  command[0] = clamp(command[0], kMaxLinearVelocity);
  command[1] = clamp(command[1], kMaxLinearVelocity);
  command[2] = clamp(command[2], kMaxLinearVelocity);
  command[3] = clamp(command[3], kMaxAngularVelocity);
  command[4] = clamp(command[4], kMaxAngularVelocity);
  command[5] = clamp(command[5], kMaxAngularVelocity);
  command[6] = command[6] > 0.0 ? 1.0 : (command[6] < 0.0 ? -1.0 : 0.0);
  return true;
}

class StateJsonlWriter {
 public:
  explicit StateJsonlWriter(const std::string& path) {
    if (!path.empty() && path != "none") {
      out_.open(path, std::ios::out | std::ios::app);
      if (!out_) {
        throw std::runtime_error("failed to open state JSONL: " + path);
      }
    }
  }

  void write(const franka::RobotState& state,
             const std::array<double, 6>& command,
             double gripper_action,
             double gripper_width,
             bool gripper_grasped,
             double period_seconds) {
    if (!out_) {
      return;
    }
    out_ << "{\"stamp\":" << monotonicMilliseconds() / 1000.0
         << ",\"period\":" << period_seconds << ",\"q\":[";
    for (size_t i = 0; i < state.q.size(); ++i) {
      out_ << state.q[i] << (i + 1 == state.q.size() ? "" : ",");
    }
    out_ << "],\"dq\":[";
    for (size_t i = 0; i < state.dq.size(); ++i) {
      out_ << state.dq[i] << (i + 1 == state.dq.size() ? "" : ",");
    }
    out_ << "],\"O_T_EE\":[";
    for (size_t i = 0; i < state.O_T_EE.size(); ++i) {
      out_ << state.O_T_EE[i] << (i + 1 == state.O_T_EE.size() ? "" : ",");
    }
    out_ << "],\"cartesian_velocity_command\":[";
    for (size_t i = 0; i < command.size(); ++i) {
      out_ << command[i] << (i + 1 == command.size() ? "" : ",");
    }
    out_ << "],\"gripper_action\":" << gripper_action << ",\"action_command\":[";
    for (double value : command) {
      out_ << value << ",";
    }
    out_ << gripper_action << "],\"gripper_width\":" << gripper_width
         << ",\"gripper_is_grasped\":" << (gripper_grasped ? "true" : "false")
         << ",\"carrying_object\":" << (gripper_grasped ? "true" : "false") << "}\n";
  }

 private:
  std::ofstream out_;
};

void runGripperOpen(franka::Gripper& gripper,
                    std::atomic<double>& width,
                    std::atomic<bool>& grasped) {
  const franka::GripperState before = gripper.readOnce();
  if (before.max_width <= 0.0) {
    throw std::runtime_error("gripper max_width is invalid; run homing first");
  }
  gripper.move(before.max_width, kGripperSpeed);
  const franka::GripperState after = gripper.readOnce();
  width.store(after.width);
  grasped.store(after.is_grasped);
}

void runGripperGrasp(franka::Gripper& gripper,
                     std::atomic<double>& width,
                     std::atomic<bool>& grasped) {
  const franka::GripperState before = gripper.readOnce();
  if (before.max_width <= 0.0) {
    throw std::runtime_error("gripper max_width is invalid; run homing first");
  }
  const bool ok =
      gripper.grasp(0.0, kGraspSpeed, kGraspForce, kGraspEpsilonInner, kGraspEpsilonOuter);
  const franka::GripperState after = gripper.readOnce();
  width.store(after.width);
  grasped.store(ok && after.width > 0.01);
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const std::string hostname = safe_controls::robotHostname(argc, argv);
    const std::string state_jsonl = argc >= 3 ? std::string(argv[2]) : "";
    const double max_runtime =
        argc >= 4 ? safe_controls::parseDouble(argv[3], "max_runtime_seconds") : 300.0;
    if (max_runtime <= 0.0 || max_runtime > 3600.0) {
      throw std::invalid_argument("max_runtime_seconds must be in (0, 3600]");
    }

    franka::Robot robot(hostname, franka::RealtimeConfig::kIgnore);
    safe_controls::setConservativeBehavior(robot);
    franka::Gripper gripper(hostname);
    const franka::RobotState before = robot.readOnce();
    safe_controls::printCompactState(before);
    if (safe_controls::stateHasErrors(before)) {
      std::cerr << "Refusing to enter control while robot reports errors.\n";
      return 2;
    }
    const franka::GripperState gripper_before = gripper.readOnce();
    std::atomic<double> gripper_width{gripper_before.width};
    std::atomic<bool> gripper_grasped{gripper_before.is_grasped};

    std::array<std::atomic<double>, 7> target{};
    for (auto& value : target) {
      value.store(0.0);
    }
    std::atomic<bool> keep_running{true};
    std::atomic<int64_t> last_command_ms{monotonicMilliseconds()};
    std::atomic<bool> gripper_busy{false};
    std::atomic<double> gripper_action{0.0};
    std::thread gripper_thread;
    StateJsonlWriter state_writer(state_jsonl);

    std::cout << "Policy Cartesian velocity stream is active.\n"
              << "stdin line format: vx vy vz wx wy wz gripper_action\n"
              << "velocity limits: linear <= " << kMaxLinearVelocity
              << " m/s, angular <= " << kMaxAngularVelocity << " rad/s\n"
              << "watchdog: " << kWatchdogMs << " ms; send 'quit' to stop.\n";

    std::thread stdin_thread([&]() {
      std::string line;
      while (keep_running.load() && std::getline(std::cin, line)) {
        if (line == "quit" || line == "q") {
          keep_running.store(false);
          break;
        }
        std::array<double, 7> parsed{};
        if (!parseCommandLine(line, parsed)) {
          std::cerr << "ignored malformed command line: " << line << "\n";
          continue;
        }
        for (size_t i = 0; i < parsed.size(); ++i) {
          target[i].store(parsed[i]);
        }
        last_command_ms.store(monotonicMilliseconds());
      }
      keep_running.store(false);
    });

    std::array<double, 6> command{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
    double elapsed = 0.0;
    double last_gripper_command = 0.0;
    try {
      robot.control([&](const franka::RobotState& state,
                        franka::Duration period) -> franka::CartesianVelocities {
        elapsed += period.toSec();
        if (safe_controls::stateHasErrors(state) || elapsed >= max_runtime) {
          keep_running.store(false);
        }

        std::array<double, 6> desired{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
        const bool fresh = monotonicMilliseconds() - last_command_ms.load() <= kWatchdogMs;
        if (keep_running.load() && fresh) {
          for (size_t i = 0; i < desired.size(); ++i) {
            desired[i] = target[i].load();
          }
        }

        const double requested_gripper = fresh ? target[6].load() : 0.0;
        if (requested_gripper != 0.0 && requested_gripper != last_gripper_command &&
            !gripper_busy.exchange(true)) {
          if (gripper_thread.joinable()) {
            gripper_thread.join();
          }
          gripper_action.store(requested_gripper);
          gripper_thread = std::thread([&, requested_gripper]() {
            try {
              if (requested_gripper > 0.0) {
                runGripperOpen(gripper, gripper_width, gripper_grasped);
              } else {
                runGripperGrasp(gripper, gripper_width, gripper_grasped);
              }
            } catch (const std::exception& e) {
              std::cerr << "gripper command failed: " << e.what() << "\n";
            }
            gripper_action.store(0.0);
            gripper_busy.store(false);
          });
        }
        last_gripper_command = requested_gripper;

        for (size_t i = 0; i < 3; ++i) {
          const double max_delta = kMaxLinearAcceleration * period.toSec();
          command[i] += clamp(desired[i] - command[i], max_delta);
        }
        for (size_t i = 3; i < 6; ++i) {
          const double max_delta = kMaxAngularAcceleration * period.toSec();
          command[i] += clamp(desired[i] - command[i], max_delta);
        }

        state_writer.write(state,
                           command,
                           gripper_action.load(),
                           gripper_width.load(),
                           gripper_grasped.load(),
                           period.toSec());

        const bool stopped = std::all_of(command.begin(), command.end(), [](double value) {
          return std::abs(value) < 1e-5;
        });
        if (!keep_running.load() && stopped) {
          return franka::MotionFinished(franka::CartesianVelocities(command));
        }
        return franka::CartesianVelocities(command);
      });
    } catch (...) {
      keep_running.store(false);
      if (gripper_thread.joinable()) {
        gripper_thread.join();
      }
      if (stdin_thread.joinable()) {
        stdin_thread.detach();
      }
      throw;
    }

    keep_running.store(false);
    if (stdin_thread.joinable()) {
      stdin_thread.join();
    }
    if (gripper_thread.joinable()) {
      gripper_thread.join();
    }
    const franka::RobotState after = robot.readOnce();
    safe_controls::printCompactState(after);
    return safe_controls::stateHasErrors(after) ? 2 : 0;
  } catch (const franka::ControlException& e) {
    std::cerr << "libfranka control error: " << e.what() << "\n";
    try {
      franka::Robot recovery_robot(safe_controls::robotHostname(argc, argv),
                                   franka::RealtimeConfig::kIgnore);
      const franka::RobotState error_state = recovery_robot.readOnce();
      safe_controls::printCompactState(error_state);
      if (safe_controls::stateHasErrors(error_state)) {
        std::cerr << "Attempting automatic error recovery.\n";
        recovery_robot.automaticErrorRecovery();
        safe_controls::printCompactState(recovery_robot.readOnce());
      }
    } catch (const std::exception& recovery_error) {
      std::cerr << "automatic error recovery failed: " << recovery_error.what() << "\n";
    }
    return 1;
  } catch (const franka::Exception& e) {
    std::cerr << "libfranka error: " << e.what() << "\n";
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
}
