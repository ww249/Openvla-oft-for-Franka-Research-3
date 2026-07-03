#!/usr/bin/env python3
"""Create an OpenVLA conversion manifest from recorded ROS2 episode metadata.

This is the first, ROS-free conversion step. It validates the episode JSONL
written by episode_bag_recorder and emits a stable manifest that a later
rosbag2_py/RLDS converter can consume.
"""

import argparse
import json
from pathlib import Path


def read_jsonl(path: Path) -> list[dict]:
    rows = []
    with path.open("r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, 1):
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError as exc:
                raise ValueError(f"{path}:{line_no}: invalid JSON: {exc}") from exc
    return rows


def normalize_episode(row: dict, index: int) -> dict:
    required = ["episode_id", "task", "bag_dir", "topics", "started_at", "stopped_at"]
    missing = [key for key in required if key not in row]
    if missing:
        raise ValueError(f"episode {index}: missing keys: {', '.join(missing)}")

    bag_dir = Path(row["bag_dir"]).expanduser()
    return {
        "episode_id": row["episode_id"],
        "bag_dir": str(bag_dir),
        "language_instruction": row["task"],
        "success": bool(row.get("success", False)),
        "started_at": row["started_at"],
        "stopped_at": row["stopped_at"],
        "source_format": "rosbag2",
        "storage": row.get("storage", "sqlite3"),
        "topics": {
            "action": "/teleop/action_json",
            "joint_state": "/joint_states",
            "primary_image": "/camera/image_raw",
            "tf": "/tf",
            "tf_static": "/tf_static",
        },
        "openvla_schema": {
            "observation": {
                "image_primary": "primary_image",
                "state": "joint_positions_plus_gripper",
            },
            "action": "joint_velocity_7d_plus_gripper",
            "language_instruction": "language_instruction",
        },
    }


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--episodes-jsonl",
        default="datasets/rosbags/episodes.jsonl",
        help="Path written by episode_bag_recorder.",
    )
    parser.add_argument(
        "--output",
        default="datasets/openvla_manifest.json",
        help="Output manifest path.",
    )
    parser.add_argument(
        "--include-failures",
        action="store_true",
        help="Keep failed episodes in the output manifest.",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    episodes_jsonl = Path(args.episodes_jsonl).expanduser().resolve()
    output = Path(args.output).expanduser().resolve()

    rows = read_jsonl(episodes_jsonl)
    episodes = [normalize_episode(row, idx) for idx, row in enumerate(rows)]
    if not args.include_failures:
        episodes = [episode for episode in episodes if episode["success"]]

    output.parent.mkdir(parents=True, exist_ok=True)
    payload = {
        "format": "openvla_rosbag_conversion_manifest_v1",
        "episode_count": len(episodes),
        "episodes": episodes,
    }
    with output.open("w", encoding="utf-8") as f:
        json.dump(payload, f, indent=2, ensure_ascii=False)
        f.write("\n")
    print(f"wrote {len(episodes)} episodes to {output}")


if __name__ == "__main__":
    main()
