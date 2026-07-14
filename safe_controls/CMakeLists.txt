cmake_minimum_required(VERSION 3.16)
project(franka_safe_controls LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(FRANKA_BUILD_DIR
    "${CMAKE_CURRENT_LIST_DIR}/../franka/libfranka/build"
    CACHE PATH "Path to the libfranka build directory")

find_package(Franka REQUIRED CONFIG PATHS "${FRANKA_BUILD_DIR}" NO_DEFAULT_PATH)

add_library(safe_controls_common INTERFACE)
target_include_directories(safe_controls_common INTERFACE
    "${CMAKE_CURRENT_LIST_DIR}/include")
target_link_libraries(safe_controls_common INTERFACE Franka::Franka)

foreach(target
    read_state_once
    recover_errors
    read_pose_once
    read_gripper_once
    gripper_homing
    hold_current_position
    tiny_joint_velocity
    tiny_joint_position
    keyboard_joint_pulse
    keyboard_cartesian_velocity
    policy_cartesian_velocity_stream
    level_tool_z
    reset_to_default_pose
    tiny_joint_velocity_vector
    tiny_gripper_move)
  add_executable(${target} "src/${target}.cpp")
  target_link_libraries(${target} PRIVATE safe_controls_common)
endforeach()
