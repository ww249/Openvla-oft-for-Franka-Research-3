#!/usr/bin/env python3
from __future__ import annotations

import csv
import json
import os
import select
import sys
import termios
import time
import tty
from pathlib import Path
from typing import Optional

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from std_msgs.msg import String

from .keyboard_core import KeyToActionMapper, TeleopConfig


HELP = """
Franka Cartesian keyboard teleop

  w/s        x +/-
  a/d        y +/-
  r/f        z +/-
  space      stop
  e          episode start
  c          episode success
  x          episode failure
  q          quit

Optional rotation when enable_rotation=true:
  u/o roll, i/k pitch, j/l yaw

Terminal input has no true key-up event. No fresh key after key_timeout is
recorded as event=release_timeout with a zero Twist/action.
"""


class RawTerminal:
    def __enter__(self):
        self._stream = sys.stdin
        self._close_stream = False
        if not self._stream.isatty():
            try:
                self._stream = open("/dev/tty", "r", encoding="utf-8")
                self._close_stream = True
            except OSError as exc:
                raise RuntimeError("keyboard_cartesian_teleop requires an interactive terminal") from exc
        self._settings = termios.tcgetattr(self._stream)
        tty.setcbreak(self._stream.fileno())
        return self

    def __exit__(self, exc_type, exc, tb):
        termios.tcsetattr(self._stream, termios.TCSADRAIN, self._settings)
        if self._close_stream:
            self._stream.close()

    def read_key(self, timeout_sec: float) -> Optional[str]:
        readable, _, _ = select.select([self._stream], [], [], timeout_sec)
        if not readable:
            return None
        return self._stream.read(1)


class FrankaKeyboardTeleopNode(Node):
    def __init__(self) -> None:
        super().__init__("franka_keyboard_teleop_node")
        self.declare_parameter("linear_speed", 0.03)
        self.declare_parameter("angular_speed", 0.05)
        self.declare_parameter("publish_rate", 20.0)
        self.declare_parameter("key_timeout", 0.15)
        self.declare_parameter("enable_rotation", False)
        self.declare_parameter("frame_id", "fr3_link0")
        self.declare_parameter("servo_twist_topic", "/servo_node/delta_twist_cmds")
        self.declare_parameter("action_topic", "/teleop/action_cmd")
        self.declare_parameter("episode_topic", "/teleop/episode_event")
        self.declare_parameter("instruction", "teleoperate the Franka arm")
        self.declare_parameter("write_csv", True)
        self.declare_parameter("output_dir", os.path.expanduser("~/franka_datasets/keyboard_teleop"))

        self.frame_id = str(self.get_parameter("frame_id").value)
        self.publish_rate = float(self.get_parameter("publish_rate").value)
        self.dt = 1.0 / max(self.publish_rate, 1.0)
        self.key_timeout = float(self.get_parameter("key_timeout").value)
        self.instruction = str(self.get_parameter("instruction").value)
        self.write_csv = bool(self.get_parameter("write_csv").value)
        self.output_dir = Path(str(self.get_parameter("output_dir").value)).expanduser()

        cfg = TeleopConfig(
            linear_speed=float(self.get_parameter("linear_speed").value),
            angular_speed=float(self.get_parameter("angular_speed").value),
            publish_rate=self.publish_rate,
            key_timeout=self.key_timeout,
            enable_rotation=bool(self.get_parameter("enable_rotation").value),
        )
        self.mapper = KeyToActionMapper(cfg)
        self.twist_pub = self.create_publisher(
            TwistStamped, str(self.get_parameter("servo_twist_topic").value), 10
        )
        self.action_pub = self.create_publisher(String, str(self.get_parameter("action_topic").value), 10)
        self.episode_pub = self.create_publisher(String, str(self.get_parameter("episode_topic").value), 10)

        self.episode_id = 0
        self.step_id = 0
        self.last_motion_key: Optional[str] = None
        self.last_key_time = 0.0
        self.should_quit = False
        self.quit_action_published = False
        self.actions_file = None
        self.episodes_file = None
        self.actions_writer = None
        self.episodes_writer = None
        if self.write_csv:
            self._open_csv()

        self.get_logger().info(HELP)
        self.get_logger().info(
            "Publishing TwistStamped to "
            f"{self.get_parameter('servo_twist_topic').value}; action labels to "
            f"{self.get_parameter('action_topic').value}"
        )

    def _open_csv(self) -> None:
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.actions_file = (self.output_dir / "actions.csv").open("w", newline="", encoding="utf-8")
        self.episodes_file = (self.output_dir / "episodes.csv").open("w", newline="", encoding="utf-8")
        self.actions_writer = csv.DictWriter(
            self.actions_file,
            fieldnames=[
                "timestamp_ns",
                "episode_id",
                "step_id",
                "key",
                "dx",
                "dy",
                "dz",
                "droll",
                "dpitch",
                "dyaw",
                "gripper",
                "is_zero_command",
                "event",
            ],
        )
        self.episodes_writer = csv.DictWriter(
            self.episodes_file,
            fieldnames=["timestamp_ns", "episode_id", "event", "instruction"],
        )
        self.actions_writer.writeheader()
        self.episodes_writer.writeheader()

    def now_ns(self) -> int:
        return int(self.get_clock().now().nanoseconds)

    def publish_episode_event(self, event: str) -> None:
        if event == "start":
            self.episode_id += 1
            self.step_id = 0
        payload = {
            "timestamp_ns": self.now_ns(),
            "episode_id": self.episode_id,
            "event": event,
            "instruction": self.instruction,
        }
        self.episode_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))
        if self.episodes_writer:
            self.episodes_writer.writerow(payload)
            self.episodes_file.flush()
        self.get_logger().info(f"episode_event: {payload}")

    def publish_zero_twist(self) -> None:
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        self.twist_pub.publish(msg)

    def publish_action_and_twist(self, key: Optional[str]) -> None:
        action = self.mapper.map_key(
            key,
            dt=self.dt,
            timestamp_ns=self.now_ns(),
            episode_id=self.episode_id,
            step_id=self.step_id,
        )
        vx, vy, vz, vroll, vpitch, vyaw = self.mapper.velocity_tuple(action, self.dt)

        twist = TwistStamped()
        twist.header.stamp = self.get_clock().now().to_msg()
        twist.header.frame_id = self.frame_id
        twist.twist.linear.x = vx
        twist.twist.linear.y = vy
        twist.twist.linear.z = vz
        twist.twist.angular.x = vroll
        twist.twist.angular.y = vpitch
        twist.twist.angular.z = vyaw
        self.twist_pub.publish(twist)

        payload = action.to_dict()
        self.action_pub.publish(String(data=json.dumps(payload, separators=(",", ":"))))
        if self.actions_writer:
            self.actions_writer.writerow(payload)
            self.actions_file.flush()

        self.step_id += 1
        if action.event == "quit":
            self.should_quit = True
            self.quit_action_published = True
        if action.event in ("stop", "release_timeout", "quit"):
            self.last_motion_key = None

    def key_for_cycle(self, key: Optional[str], now_monotonic: float) -> Optional[str]:
        if key is not None:
            if key in KeyToActionMapper.XYZ_KEYS or (
                self.mapper.config.enable_rotation and key in KeyToActionMapper.RPY_KEYS
            ):
                self.last_motion_key = key
                self.last_key_time = now_monotonic
            return key
        if self.last_motion_key and now_monotonic - self.last_key_time < self.key_timeout:
            return self.last_motion_key
        return ""

    def close_files(self) -> None:
        if self.actions_file:
            self.actions_file.close()
            self.actions_file = None
        if self.episodes_file:
            self.episodes_file.close()
            self.episodes_file = None

    def spin_keyboard(self) -> None:
        period = self.dt
        try:
            with RawTerminal() as terminal:
                while rclpy.ok() and not self.should_quit:
                    key = terminal.read_key(period)
                    if key == "\x03":
                        self.publish_episode_event("abort")
                        self.publish_action_and_twist("q")
                        break
                    if key == "e":
                        self.publish_episode_event("start")
                        self.publish_action_and_twist("")
                    elif key == "c":
                        self.publish_episode_event("success")
                        self.publish_action_and_twist(" ")
                    elif key == "x":
                        self.publish_episode_event("failure")
                        self.publish_action_and_twist(" ")
                    else:
                        self.publish_action_and_twist(self.key_for_cycle(key, time.monotonic()))
                    rclpy.spin_once(self, timeout_sec=0.0)
        finally:
            if not self.quit_action_published:
                self.publish_action_and_twist("q")
            self.publish_zero_twist()
            self.close_files()


def main() -> None:
    rclpy.init()
    node = FrankaKeyboardTeleopNode()
    try:
        node.spin_keyboard()
    except RuntimeError as exc:
        node.get_logger().error(str(exc))
    except KeyboardInterrupt:
        node.publish_episode_event("abort")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
