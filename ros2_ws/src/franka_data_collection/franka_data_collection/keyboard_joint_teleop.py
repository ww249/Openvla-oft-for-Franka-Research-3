#!/usr/bin/env python3
import json
import select
import sys
import termios
import time
import tty
from dataclasses import dataclass

import rclpy
from control_msgs.msg import JointJog
from rclpy.node import Node
from std_msgs.msg import String


FRANKA_JOINTS = [
    "fr3_joint1",
    "fr3_joint2",
    "fr3_joint3",
    "fr3_joint4",
    "fr3_joint5",
    "fr3_joint6",
    "fr3_joint7",
]


HELP = """
Franka keyboard joint teleop

  1..7        select joint
  j / l       negative / positive velocity on selected joint
  [ / ]       close / open gripper action marker
  space       publish zero command
  q           quit

Published:
  /servo_node/delta_joint_cmds  control_msgs/JointJog
  /teleop/action_json           std_msgs/String, 8 values = 7 joint velocities + gripper
"""


@dataclass
class TeleopState:
    selected_joint: int = 0
    gripper_action: float = 0.0


class RawTerminal:
    def __enter__(self):
        if not sys.stdin.isatty():
            raise RuntimeError("keyboard_joint_teleop requires an interactive terminal")
        self._settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, exc_type, exc, tb):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._settings)

    @staticmethod
    def read_key(timeout_sec: float) -> str | None:
        readable, _, _ = select.select([sys.stdin], [], [], timeout_sec)
        if not readable:
            return None
        return sys.stdin.read(1)


class KeyboardJointTeleop(Node):
    def __init__(self) -> None:
        super().__init__("keyboard_joint_teleop")
        self.declare_parameter("joint_names", FRANKA_JOINTS)
        self.declare_parameter("joint_velocity", 0.03)
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("joint_jog_topic", "/servo_node/delta_joint_cmds")
        self.declare_parameter("action_json_topic", "/teleop/action_json")
        self.declare_parameter("frame_id", "fr3_link0")

        self.joint_names = list(self.get_parameter("joint_names").value)
        self.joint_velocity = float(self.get_parameter("joint_velocity").value)
        self.publish_rate_hz = float(self.get_parameter("publish_rate_hz").value)
        self.frame_id = str(self.get_parameter("frame_id").value)

        joint_jog_topic = str(self.get_parameter("joint_jog_topic").value)
        action_json_topic = str(self.get_parameter("action_json_topic").value)
        self.joint_pub = self.create_publisher(JointJog, joint_jog_topic, 10)
        self.action_pub = self.create_publisher(String, action_json_topic, 10)
        self.state = TeleopState()

    def publish_action(self, velocities: list[float]) -> None:
        now = self.get_clock().now().to_msg()

        jog = JointJog()
        jog.header.stamp = now
        jog.header.frame_id = self.frame_id
        jog.joint_names = list(self.joint_names)
        jog.velocities = list(velocities)
        jog.duration = 1.0 / max(self.publish_rate_hz, 1.0)
        self.joint_pub.publish(jog)

        payload = {
            "stamp": {"sec": now.sec, "nanosec": now.nanosec},
            "joint_names": self.joint_names,
            "joint_velocities": velocities,
            "gripper_action": self.state.gripper_action,
            "action": velocities + [self.state.gripper_action],
            "source": "keyboard_joint_teleop",
        }
        msg = String()
        msg.data = json.dumps(payload, separators=(",", ":"))
        self.action_pub.publish(msg)

    def handle_key(self, key: str) -> bool:
        velocities = [0.0] * len(self.joint_names)

        if key == "q":
            return False
        if key in "1234567":
            self.state.selected_joint = int(key) - 1
            self.get_logger().info(f"selected joint {self.state.selected_joint + 1}")
            self.publish_action(velocities)
            return True
        if key == "j":
            velocities[self.state.selected_joint] = -self.joint_velocity
        elif key == "l":
            velocities[self.state.selected_joint] = self.joint_velocity
        elif key == "[":
            self.state.gripper_action = -1.0
        elif key == "]":
            self.state.gripper_action = 1.0
        elif key == " ":
            self.state.gripper_action = 0.0
        else:
            return True

        self.publish_action(velocities)
        return True


def main() -> None:
    rclpy.init()
    node = KeyboardJointTeleop()
    print(HELP)
    if not sys.stdin.isatty():
        node.get_logger().error("keyboard_joint_teleop requires an interactive terminal")
        node.destroy_node()
        rclpy.shutdown()
        return
    period = 1.0 / max(node.publish_rate_hz, 1.0)

    try:
        with RawTerminal():
            running = True
            while rclpy.ok() and running:
                key = RawTerminal.read_key(period)
                if key is not None:
                    running = node.handle_key(key)
                rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(0.001)
    finally:
        node.publish_action([0.0] * len(node.joint_names))
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
