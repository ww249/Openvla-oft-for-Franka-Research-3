#!/usr/bin/env python3
import argparse
import io
import json
import math
import shutil
from bisect import bisect_left
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from PIL import Image as PILImage
import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Image
from std_msgs.msg import String

PIL_LANCZOS = getattr(getattr(PILImage, "Resampling", PILImage), "LANCZOS")
PIL_BILINEAR = getattr(getattr(PILImage, "Resampling", PILImage), "BILINEAR")


def stamp_to_seconds(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def bag_time_to_seconds(timestamp_ns: int) -> float:
    return float(timestamp_ns) * 1e-9


def load_episode_manifest(output_dir: Path) -> dict[str, dict]:
    manifest = output_dir / "episodes.jsonl"
    if not manifest.exists():
        return {}
    episodes = {}
    for line in manifest.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            continue
        bag_dir = row.get("bag_dir")
        if bag_dir:
            episodes[str(Path(bag_dir).resolve())] = row
    return episodes


def read_bag_messages(bag_dir: Path, topics: set[str]) -> dict[str, list[tuple[float, Any]]]:
    storage_options = rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions("", "")
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    type_map = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    msg_types = {
        topic: get_message(type_name)
        for topic, type_name in type_map.items()
        if topic in topics
    }
    messages: dict[str, list[tuple[float, Any]]] = {topic: [] for topic in topics}

    while reader.has_next():
        topic, data, timestamp_ns = reader.read_next()
        if topic not in msg_types:
            continue
        msg = deserialize_message(data, msg_types[topic])
        timestamp = bag_time_to_seconds(timestamp_ns)
        if hasattr(msg, "header"):
            timestamp = stamp_to_seconds(msg.header.stamp)
        messages.setdefault(topic, []).append((timestamp, msg))
    return messages


def parse_json_messages(rows: list[tuple[float, String]]) -> list[tuple[float, dict]]:
    parsed = []
    for bag_stamp, msg in rows:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            continue
        stamp = float(payload.get("stamp") or bag_stamp)
        parsed.append((stamp, payload))
    parsed.sort(key=lambda item: item[0])
    return parsed


def pose_from_transform(values: list[float]) -> dict:
    if len(values) != 16:
        return {"position": [], "quaternion_xyzw": []}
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


def nearest(rows: list[tuple[float, Any]], timestamp: float, max_dt: float) -> tuple[float, Any] | None:
    if not rows:
        return None
    stamps = [row[0] for row in rows]
    index = bisect_left(stamps, timestamp)
    candidates = []
    if index < len(rows):
        candidates.append(rows[index])
    if index > 0:
        candidates.append(rows[index - 1])
    best = min(candidates, key=lambda item: abs(item[0] - timestamp))
    if abs(best[0] - timestamp) > max_dt:
        return None
    return best


def image_to_bgr(msg: Image) -> np.ndarray:
    channels = 3
    if msg.encoding not in {"rgb8", "bgr8"}:
        raise ValueError(f"unsupported image encoding: {msg.encoding}")
    image = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(msg.height, msg.width, channels)
    if msg.encoding == "rgb8":
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    return image


def resize_square(image: np.ndarray, size: int) -> np.ndarray:
    if size <= 0:
        return image
    return cv2.resize(image, (size, size), interpolation=cv2.INTER_AREA)


def openvla_oft_preprocess_bgr(image: np.ndarray, size: int, center_crop: bool) -> np.ndarray:
    if size <= 0:
        return image
    rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)

    # Mirror OpenVLA-OFT inference preprocessing: JPEG round-trip, Lanczos resize,
    # then optional 0.9 center crop resized back to the policy input size.
    encoded = io.BytesIO()
    PILImage.fromarray(rgb).save(encoded, format="JPEG", quality=95)
    encoded.seek(0)
    pil_image = PILImage.open(encoded).convert("RGB")
    pil_image = pil_image.resize((size, size), resample=PIL_LANCZOS)

    if center_crop:
        crop_scale = 0.9
        crop_side = math.sqrt(crop_scale) * size
        left = (size - crop_side) / 2.0
        top = (size - crop_side) / 2.0
        pil_image = pil_image.crop((left, top, left + crop_side, top + crop_side))
        pil_image = pil_image.resize((size, size), resample=PIL_BILINEAR)

    return cv2.cvtColor(np.asarray(pil_image, dtype=np.uint8), cv2.COLOR_RGB2BGR)


def preprocess_image_for_training(image: np.ndarray, args: argparse.Namespace) -> np.ndarray:
    if args.resize_strategy == "openvla-oft":
        return openvla_oft_preprocess_bgr(image, args.image_size, args.center_crop)
    if args.resize_strategy == "direct":
        return resize_square(image, args.image_size)
    raise ValueError(f"unsupported resize strategy: {args.resize_strategy}")


def action_from_payload(payload: dict, step_dt: float) -> list[float]:
    action = payload.get("action") or payload.get("action_command") or []
    if len(action) == 6:
        action = list(action) + [float(payload.get("gripper_action", 0.0))]
    values = [float(value) for value in action[:7]]
    if len(values) >= 6:
        values[:6] = [value * step_dt for value in values[:6]]
    return values


def action_is_noop(action: list[float], linear_eps: float, angular_eps: float, gripper_eps: float) -> bool:
    if len(action) != 7:
        return True
    linear = max(abs(value) for value in action[:3])
    angular = max(abs(value) for value in action[3:6])
    gripper = abs(action[6])
    return linear <= linear_eps and angular <= angular_eps and gripper <= gripper_eps


def trim_noop_edges(rows: list[dict], args: argparse.Namespace) -> tuple[list[dict], dict]:
    if not rows:
        return rows, {"start_steps": 0, "end_steps": 0, "start_sec": 0.0, "end_sec": 0.0}
    first = 0
    last = len(rows) - 1
    while first <= last and action_is_noop(
        rows[first].get("action", []),
        args.noop_linear_eps,
        args.noop_angular_eps,
        args.noop_gripper_eps,
    ):
        first += 1
    while last >= first and action_is_noop(
        rows[last].get("action", []),
        args.noop_linear_eps,
        args.noop_angular_eps,
        args.noop_gripper_eps,
    ):
        last -= 1
    trimmed = rows[first : last + 1] if first <= last else []
    start_sec = 0.0
    end_sec = 0.0
    if rows and trimmed:
        start_sec = max(0.0, float(trimmed[0]["timestamp"]) - float(rows[0]["timestamp"]))
        end_sec = max(0.0, float(rows[-1]["timestamp"]) - float(trimmed[-1]["timestamp"]))
    elif len(rows) > 1:
        start_sec = float(rows[-1]["timestamp"]) - float(rows[0]["timestamp"])
    return trimmed, {
        "start_steps": first,
        "end_steps": len(rows) - last - 1,
        "start_sec": round(start_sec, 6),
        "end_sec": round(end_sec, 6),
    }


def cartesian_velocity_from_payload(payload: dict) -> list[float]:
    velocity = payload.get("cartesian_velocity") or payload.get("cartesian_velocity_command") or []
    if not velocity:
        action = payload.get("action") or payload.get("action_command") or []
        velocity = action[:6]
    return [float(value) for value in velocity[:6]]


def proprio_from_payload(payload: dict) -> list[float]:
    proprio = payload.get("proprio") or []
    return [float(value) for value in proprio[:15]]


def proprio_from_robot_and_gripper(robot_payload: dict, gripper_payload: dict) -> list[float]:
    q = [float(value) for value in robot_payload.get("q", [])]
    pose = robot_payload.get("ee_pose") or {}
    position = pose.get("position") or []
    quaternion = pose.get("quaternion_xyzw") or []
    if not position or not quaternion:
        transform = [float(value) for value in robot_payload.get("O_T_EE", [])]
        pose = pose_from_transform(transform)
        position = pose.get("position") or []
        quaternion = pose.get("quaternion_xyzw") or []
    if len(q) != 7 or len(position) != 3 or len(quaternion) != 4:
        return []
    width = float(gripper_payload.get("width", 0.0))
    return [float(value) for value in q + position + quaternion + [width]]


def write_metadata(path: Path, metadata: dict) -> None:
    path.write_text(json.dumps(metadata, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def median_image_dt(images: list[tuple[float, Any]], fallback: float) -> float:
    if len(images) < 2:
        return fallback
    deltas = [
        images[index + 1][0] - images[index][0]
        for index in range(len(images) - 1)
        if images[index + 1][0] > images[index][0]
    ]
    if not deltas:
        return fallback
    deltas.sort()
    return float(deltas[len(deltas) // 2])


def downsample_by_time(rows: list[tuple[float, Any]], target_hz: float) -> list[tuple[float, Any]]:
    if target_hz <= 0.0 or not rows:
        return rows
    min_dt = 1.0 / target_hz
    selected = []
    last_stamp: float | None = None
    for stamp, msg in rows:
        if last_stamp is None or stamp - last_stamp >= min_dt * 0.95:
            selected.append((stamp, msg))
            last_stamp = stamp
    return selected


def convert_episode(args: argparse.Namespace, bag_dir: Path, manifest_row: dict | None) -> dict:
    topics = {
        args.image_topic,
        args.action_topic,
        args.proprio_topic,
        args.robot_state_topic,
        args.gripper_state_topic,
    }
    messages = read_bag_messages(bag_dir, topics)
    raw_images = sorted(messages.get(args.image_topic, []), key=lambda item: item[0])
    images = downsample_by_time(raw_images, args.target_hz)
    actions = parse_json_messages(messages.get(args.action_topic, []))
    proprios = parse_json_messages(messages.get(args.proprio_topic, []))
    robot_states = parse_json_messages(messages.get(args.robot_state_topic, []))
    gripper_states = parse_json_messages(messages.get(args.gripper_state_topic, []))
    step_dt = median_image_dt(images, 1.0 / args.target_hz)

    episode_id = bag_dir.name
    out_dir = args.output_dir.expanduser().resolve() / episode_id
    image_dir = out_dir / "images"
    if out_dir.exists():
        shutil.rmtree(out_dir)
    image_dir.mkdir(parents=True, exist_ok=True)

    task = (
        args.instruction
        or (manifest_row or {}).get("task")
        or "pick up the banana and place it into the plate"
    )
    success = bool((manifest_row or {}).get("success", False))
    rows = []
    skipped = {"missing_action": 0, "bad_action": 0, "missing_proprio": 0, "bad_image": 0}

    for image_stamp, image_msg in images:
        action_match = nearest(actions, image_stamp, args.action_sync_dt)
        proprio_match = nearest(proprios, image_stamp, args.proprio_sync_dt)
        if action_match is None:
            skipped["missing_action"] += 1
            continue
        try:
            bgr = image_to_bgr(image_msg)
        except ValueError:
            skipped["bad_image"] += 1
            continue
        bgr = preprocess_image_for_training(bgr, args)

        step_id = len(rows)
        action_stamp, action_payload = action_match
        action = action_from_payload(action_payload, step_dt)
        if len(action) != 7:
            skipped["bad_action"] += 1
            continue
        robot_match = nearest(robot_states, image_stamp, args.proprio_sync_dt)
        gripper_match = nearest(gripper_states, image_stamp, args.proprio_sync_dt)
        if proprio_match is not None:
            proprio_stamp, proprio_payload = proprio_match
            proprio = proprio_from_payload(proprio_payload)
            if len(proprio) != 15 and robot_match is not None and gripper_match is not None:
                proprio_stamp = robot_match[0]
                proprio = proprio_from_robot_and_gripper(robot_match[1], gripper_match[1])
        elif robot_match is not None and gripper_match is not None:
            proprio_stamp = robot_match[0]
            proprio = proprio_from_robot_and_gripper(robot_match[1], gripper_match[1])
        else:
            skipped["missing_proprio"] += 1
            continue
        if len(proprio) != 15:
            skipped["missing_proprio"] += 1
            continue
        row = {
            "step_id": step_id,
            "timestamp": image_stamp,
            "image_path": "",
            "instruction": task,
            "proprio": proprio,
            "action": action,
            "cartesian_velocity_command": cartesian_velocity_from_payload(action_payload),
            "done": False,
            "success": success,
            "sync": {
                "image_action_dt": round(image_stamp - action_stamp, 6),
                "image_proprio_dt": round(image_stamp - proprio_stamp, 6),
            },
        }
        if robot_match is not None:
            robot_payload = robot_match[1]
            row["q"] = robot_payload.get("q", [])
            row["dq"] = robot_payload.get("dq", [])
            row["ee_pose"] = robot_payload.get("ee_pose", {})
        if gripper_match is not None:
            row["gripper_state"] = gripper_match[1]
        row["_bgr"] = bgr
        rows.append(row)

    rows_before_trim = len(rows)
    rows, trim = trim_noop_edges(rows, args)
    if len(rows) < args.action_chunk_size + 1:
        skipped["too_short_after_trim"] = len(rows)
        rows = []

    for step_id, row in enumerate(rows):
        image_name = f"{step_id:06d}.jpg"
        cv2.imwrite(str(image_dir / image_name), row.pop("_bgr"), [int(cv2.IMWRITE_JPEG_QUALITY), args.jpeg_quality])
        row["step_id"] = step_id
        row["image_path"] = f"images/{image_name}"
        row["done"] = False
    if rows:
        rows[-1]["done"] = True

    with (out_dir / "data.jsonl").open("w", encoding="utf-8") as stream:
        for row in rows:
            stream.write(json.dumps(row, ensure_ascii=False, separators=(",", ":")) + "\n")

    metadata = {
        "episode_id": episode_id,
        "source_bag": str(bag_dir),
        "instruction": task,
        "success": success,
        "num_steps": len(rows),
        "raw_image_count": len(raw_images),
        "raw_image_size": [int(raw_images[0][1].height), int(raw_images[0][1].width)] if raw_images else [],
        "image_size": [args.image_size, args.image_size],
        "image_resize": args.resize_strategy,
        "image_resize_reference": "OpenVLA-OFT resize_image_for_policy + center_crop_image",
        "image_resize_center_crop": bool(args.center_crop),
        "image_resize_crop_scale": 0.9 if args.center_crop else 1.0,
        "target_hz": args.target_hz,
        "target_dt_s": 1.0 / args.target_hz,
        "image_topic": args.image_topic,
        "action_topic": args.action_topic,
        "proprio_topic": args.proprio_topic,
        "action_layout": ["dx", "dy", "dz", "drx", "dry", "drz", "gripper_action"],
        "action_coordinate_frame": "franka_base",
        "action_frame_id": "fr3_link0",
        "action_chunk_size": args.action_chunk_size,
        "action_chunk_source": "constructed by OpenVLA-OFT dataloader from per-step action",
        "action_source": "cartesian velocity command integrated over one image step",
        "action_dt_s": step_dt,
        "raw_cartesian_velocity_layout": ["vx", "vy", "vz", "wx", "wy", "wz"],
        "raw_cartesian_velocity_coordinate_frame": "franka_base",
        "raw_cartesian_velocity_frame_id": "fr3_link0",
        "proprio_layout": [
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
        "gripper_action_convention": "1=open, -1=close, 0=no-op",
        "image_downsample_hz": args.target_hz,
        "action_sync_dt_s": args.action_sync_dt,
        "proprio_sync_dt_s": args.proprio_sync_dt,
        "noop_trim": trim,
        "num_steps_before_noop_trim": rows_before_trim,
        "skipped": skipped,
        "manifest": manifest_row or {},
    }
    write_metadata(out_dir / "metadata.json", metadata)
    return metadata


def discover_bags(input_path: Path) -> list[Path]:
    input_path = input_path.expanduser().resolve()
    if (input_path / "metadata.yaml").exists():
        return [input_path]
    return sorted(path for path in input_path.iterdir() if (path / "metadata.yaml").exists())


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, default=Path("datasets/rosbags"))
    parser.add_argument("--output-dir", type=Path, default=Path("datasets/openvla_intermediate"))
    parser.add_argument("--instruction", default="")
    parser.add_argument("--image-topic", default="/camera/image_raw")
    parser.add_argument("--action-topic", default="/teleop/action_json")
    parser.add_argument("--proprio-topic", default="/franka/proprio_json")
    parser.add_argument("--robot-state-topic", default="/franka/robot_state_json")
    parser.add_argument("--gripper-state-topic", default="/franka/gripper_state_json")
    parser.add_argument("--action-sync-dt", type=float, default=0.06)
    parser.add_argument("--proprio-sync-dt", type=float, default=0.03)
    parser.add_argument("--target-hz", type=float, default=10.0)
    parser.add_argument("--action-chunk-size", type=int, default=16)
    parser.add_argument("--noop-linear-eps", type=float, default=1e-6)
    parser.add_argument("--noop-angular-eps", type=float, default=1e-6)
    parser.add_argument("--noop-gripper-eps", type=float, default=1e-6)
    parser.add_argument("--image-size", type=int, default=224)
    parser.add_argument("--resize-strategy", choices=["openvla-oft", "direct"], default="openvla-oft")
    parser.add_argument("--no-center-crop", action="store_false", dest="center_crop")
    parser.add_argument("--jpeg-quality", type=int, default=95)
    parser.set_defaults(center_crop=True)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    bags = discover_bags(args.input)
    if not bags:
        raise SystemExit(f"no rosbag metadata.yaml found under {args.input}")
    input_path = args.input.expanduser().resolve()
    manifest_root = input_path if (input_path / "episodes.jsonl").exists() else input_path.parent
    manifest = load_episode_manifest(manifest_root)
    args.output_dir.expanduser().resolve().mkdir(parents=True, exist_ok=True)
    summaries = []
    for bag_dir in bags:
        row = manifest.get(str(bag_dir.resolve()))
        summary = convert_episode(args, bag_dir, row)
        summaries.append(summary)
        print(
            f"{summary['episode_id']}: {summary['num_steps']} steps, "
            f"success={summary['success']}, skipped={summary['skipped']}",
            flush=True,
        )
    index_path = args.output_dir.expanduser().resolve() / "episodes.jsonl"
    with index_path.open("w", encoding="utf-8") as stream:
        for summary in summaries:
            stream.write(json.dumps(summary, ensure_ascii=False, separators=(",", ":")) + "\n")
    print(f"wrote {len(summaries)} episode(s) to {args.output_dir.expanduser().resolve()}", flush=True)


if __name__ == "__main__":
    main()
