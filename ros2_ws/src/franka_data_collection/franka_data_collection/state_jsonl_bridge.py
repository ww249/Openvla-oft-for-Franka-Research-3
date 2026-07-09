#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class StateJsonlBridge(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("state_jsonl_bridge")
        self.path = args.state_jsonl.expanduser().resolve()
        self.offset = 0
        self.joint_names = [f"fr3_joint{i}" for i in range(1, 8)]
        self.publish_rate_hz = max(float(args.publish_rate_hz), 1e-6)
        self.action_rate_hz = max(float(args.action_rate_hz), 0.0)
        self.action_period_s = 1.0 / self.action_rate_hz if self.action_rate_hz > 0.0 else 0.0
        self.action_stride = max(1, round(self.publish_rate_hz / self.action_rate_hz)) if self.action_rate_hz > 0.0 else 1
        self.rows_seen = 0
        self.last_action_stamp: float | None = None
        self.action_pub = self.create_publisher(String, args.action_topic, 10)
        self.robot_pub = self.create_publisher(String, args.robot_state_topic, 10)
        self.gripper_pub = self.create_publisher(String, args.gripper_state_topic, 10)
        self.ee_pose_pub = self.create_publisher(String, args.ee_pose_topic, 10)
        self.proprio_pub = self.create_publisher(String, args.proprio_topic, 10)
        self.joint_pub = self.create_publisher(JointState, args.joint_state_topic, 10)
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.publish_new_rows)
        self.get_logger().info(
            f"bridging state JSONL: {self.path}; state={self.publish_rate_hz:g} Hz, action={self.action_rate_hz:g} Hz"
        )

    def read_new_rows(self) -> list[dict]:
        if not self.path.exists():
            return []
        rows = []
        try:
            current_size = self.path.stat().st_size
            if current_size < self.offset:
                self.offset = 0
            with self.path.open("r", encoding="utf-8") as stream:
                stream.seek(self.offset)
                for line in stream:
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        rows.append(json.loads(line))
                    except json.JSONDecodeError:
                        continue
                self.offset = stream.tell()
        except OSError as exc:
            self.get_logger().warning(f"failed to read {self.path}: {exc}")
        return rows

    def should_publish_action(self, row: dict) -> bool:
        if self.action_rate_hz <= 0.0:
            return False
        if self.action_rate_hz >= self.publish_rate_hz:
            return True
        try:
            stamp = float(row.get("stamp"))
        except (TypeError, ValueError):
            return (self.rows_seen - 1) % self.action_stride == 0
        if self.last_action_stamp is None or stamp < self.last_action_stamp:
            self.last_action_stamp = stamp
            return True
        if stamp - self.last_action_stamp >= self.action_period_s - 1e-6:
            self.last_action_stamp = stamp
            return True
        return False

    @staticmethod
    def pose_from_transform(values: list[float]) -> dict:
        if len(values) != 16:
            return {"position": [], "quaternion_xyzw": []}
        # libfranka O_T_EE is column-major. Translation is indices 12..14.
        r00, r01, r02 = values[0], values[4], values[8]
        r10, r11, r12 = values[1], values[5], values[9]
        r20, r21, r22 = values[2], values[6], values[10]
        trace = r00 + r11 + r22
        if trace > 0.0:
            s = math.sqrt(trace + 1.0) * 2.0
            qw = 0.25 * s
            qx = (r21 - r12) / s
            qy = (r02 - r20) / s
            qz = (r10 - r01) / s
        elif r00 > r11 and r00 > r22:
            s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
            qw = (r21 - r12) / s
            qx = 0.25 * s
            qy = (r01 + r10) / s
            qz = (r02 + r20) / s
        elif r11 > r22:
            s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
            qw = (r02 - r20) / s
            qx = (r01 + r10) / s
            qy = 0.25 * s
            qz = (r12 + r21) / s
        else:
            s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
            qw = (r10 - r01) / s
            qx = (r02 + r20) / s
            qy = (r12 + r21) / s
            qz = 0.25 * s
        norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
        if norm > 0.0:
            qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
        return {
            "position": [float(values[12]), float(values[13]), float(values[14])],
            "quaternion_xyzw": [float(qx), float(qy), float(qz), float(qw)],
        }

    def publish_new_rows(self) -> None:
        for row in self.read_new_rows():
            self.rows_seen += 1
            stamp = self.get_clock().now().to_msg()
            q = [float(value) for value in row.get("q", [])]
            dq = [float(value) for value in row.get("dq", [])]
            command = [float(value) for value in row.get("cartesian_velocity_command", [])]
            gripper_action = float(row.get("gripper_action", 0.0))
            action = [float(value) for value in row.get("action_command", [])]
            if not action:
                action = command + [gripper_action]
            transform = [float(value) for value in row.get("O_T_EE", [])]
            pose = self.pose_from_transform(transform)

            if q:
                joint = JointState()
                joint.header.stamp = stamp
                joint.name = self.joint_names[: len(q)]
                joint.position = q
                joint.velocity = dq if len(dq) == len(q) else [0.0] * len(q)
                self.joint_pub.publish(joint)

            robot_payload = {
                "stamp": row.get("stamp"),
                "q": q,
                "dq": dq,
                "O_T_EE": transform,
                "ee_pose": pose,
                "source": "safe_controls_state_jsonl",
            }
            robot_msg = String()
            robot_msg.data = json.dumps(robot_payload, separators=(",", ":"))
            self.robot_pub.publish(robot_msg)

            gripper_payload = {
                "stamp": row.get("stamp"),
                "width": float(row.get("gripper_width", 0.0)),
                "is_grasped": bool(row.get("gripper_is_grasped", False)),
                "carrying_object": bool(row.get("carrying_object", False)),
                "source": "safe_controls_state_jsonl",
            }
            gripper_msg = String()
            gripper_msg.data = json.dumps(gripper_payload, separators=(",", ":"))
            self.gripper_pub.publish(gripper_msg)

            ee_pose_payload = {
                "stamp": row.get("stamp"),
                "position": pose["position"],
                "quaternion_xyzw": pose["quaternion_xyzw"],
                "frame_id": "fr3_link0",
                "source": "safe_controls_state_jsonl",
            }
            ee_pose_msg = String()
            ee_pose_msg.data = json.dumps(ee_pose_payload, separators=(",", ":"))
            self.ee_pose_pub.publish(ee_pose_msg)

            proprio = []
            if len(q) == 7 and pose["position"] and pose["quaternion_xyzw"]:
                proprio = q[:7] + pose["position"] + pose["quaternion_xyzw"] + [gripper_payload["width"]]
            proprio_msg = String()
            proprio_msg.data = json.dumps(
                {
                    "stamp": row.get("stamp"),
                    "proprio": proprio,
                    "layout": [
                        "q1",
                        "q2",
                        "q3",
                        "q4",
                        "q5",
                        "q6",
                        "q7",
                        "ee_x",
                        "ee_y",
                        "ee_z",
                        "ee_qx",
                        "ee_qy",
                        "ee_qz",
                        "ee_qw",
                        "gripper_width",
                    ],
                    "source": "safe_controls_state_jsonl",
                },
                separators=(",", ":"),
            )
            self.proprio_pub.publish(proprio_msg)

            action_msg = String()
            action_msg.data = json.dumps(
                {
                    "stamp": row.get("stamp"),
                    "action": action,
                    "cartesian_velocity": command,
                    "gripper_action": gripper_action,
                    "gripper_width": gripper_payload["width"],
                    "gripper_is_grasped": gripper_payload["is_grasped"],
                    "frame_id": "fr3_link0",
                    "coordinate_frame": "franka_base",
                    "source": "safe_controls_state_jsonl",
                },
                separators=(",", ":"),
            )
            if self.should_publish_action(row):
                self.action_pub.publish(action_msg)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--state-jsonl",
        type=Path,
        default=Path("datasets/live/franka_fci_state.jsonl"),
        help="JSONL file written by safe_controls/keyboard_cartesian_velocity.",
    )
    parser.add_argument("--publish-rate-hz", type=float, default=100.0)
    parser.add_argument("--action-rate-hz", type=float, default=10.0)
    parser.add_argument("--joint-state-topic", default="/joint_states")
    parser.add_argument("--action-topic", default="/teleop/action_json")
    parser.add_argument("--robot-state-topic", default="/franka/robot_state_json")
    parser.add_argument("--gripper-state-topic", default="/franka/gripper_state_json")
    parser.add_argument("--ee-pose-topic", default="/franka/ee_pose_json")
    parser.add_argument("--proprio-topic", default="/franka/proprio_json")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = StateJsonlBridge(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
