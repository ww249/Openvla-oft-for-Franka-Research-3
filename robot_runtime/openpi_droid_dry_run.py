#!/usr/bin/env python3
"""Send one camera-backed DROID observation to an OpenPI policy server.

This is a dry run: it never sends commands to Franka.
"""

from __future__ import annotations

import argparse
import functools
import json
import socket
import time
from datetime import datetime, timezone
from pathlib import Path
from urllib.parse import urlparse

import cv2
import numpy as np

from action_safety import summarize_droid_actions
from franka_state import DEFAULT_READ_STATE_BINARY, read_franka_state_once


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--prompt", required=True)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--no-policy", action="store_true", help="Only capture and build the observation.")
    parser.add_argument(
        "--robot-host",
        help="Read one Franka state frame from this host and use its q in the observation.",
    )
    parser.add_argument(
        "--read-state-binary",
        type=Path,
        default=DEFAULT_READ_STATE_BINARY,
        help="Path to safe_controls/build/read_state_once.",
    )
    parser.add_argument(
        "--robot-state-timeout",
        type=float,
        default=5.0,
        help="Seconds to wait for read_state_once.",
    )
    parser.add_argument(
        "--max-abs-joint-velocity",
        type=float,
        default=0.03,
        help="Dry-run safety preview joint velocity clip, in rad/s.",
    )
    parser.add_argument(
        "--gripper-threshold",
        type=float,
        default=0.5,
        help="Dry-run gripper binarization threshold.",
    )
    parser.add_argument(
        "--connect-timeout",
        type=float,
        default=10.0,
        help="Seconds to wait for the policy websocket port before failing.",
    )
    parser.add_argument("--save-json", type=Path, help="Write dry-run metadata and action summary.")
    parser.add_argument("--save-raw-actions", action="store_true", help="Include raw policy actions in --save-json.")
    parser.add_argument("--print-actions", action="store_true", help="Print the full raw action chunk.")
    return parser.parse_args()


def read_rgb_frame(camera_index: int, warmup: int) -> np.ndarray:
    cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"failed to open /dev/video{camera_index}")
    frame = None
    ok = False
    for _ in range(max(1, warmup)):
        ok, frame = cap.read()
    cap.release()
    if not ok or frame is None:
        raise RuntimeError(f"failed to read frame from /dev/video{camera_index}")
    return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)


def make_observation(
    exterior_rgb: np.ndarray,
    prompt: str,
    *,
    joint_position: np.ndarray | None = None,
    gripper_position: np.ndarray | None = None,
) -> dict:
    from openpi_client import image_tools

    exterior = image_tools.convert_to_uint8(
        image_tools.resize_with_pad(exterior_rgb, 224, 224)
    )

    # Until a wrist camera exists, duplicate the external view so the server call can
    # validate transport and action shape. Do not use this for real robot execution.
    wrist = exterior.copy()

    return {
        "observation/exterior_image_1_left": exterior,
        "observation/wrist_image_left": wrist,
        "observation/joint_position": (
            np.zeros(7, dtype=np.float32)
            if joint_position is None
            else np.asarray(joint_position, dtype=np.float32)
        ),
        "observation/gripper_position": (
            np.zeros(1, dtype=np.float32)
            if gripper_position is None
            else np.asarray(gripper_position, dtype=np.float32)
        ),
        "prompt": prompt,
    }


def wait_for_tcp_port(host: str, port: int | None, timeout_seconds: float) -> None:
    if port is None:
        return
    tcp_host = urlparse(host).hostname if host.startswith("ws") else host
    if tcp_host is None:
        raise ValueError(f"could not parse host {host!r}")
    deadline = time.monotonic() + max(0.0, timeout_seconds)
    last_error = None
    while True:
        try:
            with socket.create_connection((tcp_host, port), timeout=1.0):
                return
        except OSError as exc:
            last_error = exc
            if time.monotonic() >= deadline:
                raise TimeoutError(
                    f"policy server is not reachable at {tcp_host}:{port} "
                    f"after {timeout_seconds:.1f}s"
                ) from last_error
            time.sleep(0.5)


def main() -> None:
    args = parse_args()
    if not args.no_policy:
        try:
            wait_for_tcp_port(args.host, args.port, args.connect_timeout)
        except TimeoutError as exc:
            raise SystemExit(str(exc)) from exc
    franka_state = None
    if args.robot_host:
        try:
            franka_state = read_franka_state_once(
                args.robot_host,
                binary=args.read_state_binary,
                timeout_seconds=args.robot_state_timeout,
            )
        except (OSError, RuntimeError, TimeoutError, ValueError) as exc:
            raise SystemExit(str(exc)) from exc
        print(
            "franka state: "
            f"robot_mode={franka_state.robot_mode} "
            f"q={franka_state.q.astype(float).tolist()}"
        )
    frame = read_rgb_frame(args.camera, args.warmup)
    timestamp = datetime.now(timezone.utc).isoformat()
    if args.no_policy:
        resized = cv2.resize(frame, (224, 224), interpolation=cv2.INTER_AREA)
        print(
            f"captured frame shape={frame.shape} dtype={frame.dtype}; "
            f"preview observation image shape={resized.shape} prompt={args.prompt!r}"
        )
        if args.save_json:
            payload = {
                "timestamp_utc": timestamp,
                "camera": args.camera,
                "prompt": args.prompt,
                "no_policy": True,
                "frame_shape": list(frame.shape),
                "preview_observation_image_shape": list(resized.shape),
                "franka_state": franka_state_payload(franka_state),
            }
            args.save_json.parent.mkdir(parents=True, exist_ok=True)
            args.save_json.write_text(json.dumps(payload, indent=2), encoding="utf-8")
            print(f"saved json: {args.save_json}")
        return

    import websockets.sync.client

    original_connect = websockets.sync.client.connect

    @functools.wraps(original_connect)
    def connect_without_keepalive(*args, **kwargs):
        kwargs.setdefault("ping_interval", None)
        kwargs.setdefault("ping_timeout", None)
        return original_connect(*args, **kwargs)

    websockets.sync.client.connect = connect_without_keepalive

    from openpi_client import websocket_client_policy

    observation = make_observation(
        frame,
        args.prompt,
        joint_position=None if franka_state is None else franka_state.q,
    )
    client = websocket_client_policy.WebsocketClientPolicy(host=args.host, port=args.port)
    server_metadata = client.get_server_metadata()
    print("server metadata:", server_metadata)
    result = client.infer(observation)
    actions = np.asarray(result["actions"])
    summary = summarize_droid_actions(
        actions,
        max_abs_joint_velocity=args.max_abs_joint_velocity,
        gripper_threshold=args.gripper_threshold,
    )
    print_action_summary(summary)
    if args.print_actions:
        print("raw actions:")
        print(actions)
    if args.save_json:
        payload = {
            "timestamp_utc": timestamp,
            "camera": args.camera,
            "host": args.host,
            "port": args.port,
            "prompt": args.prompt,
            "server_metadata": server_metadata,
            "franka_state": franka_state_payload(franka_state),
            "action_summary": summary,
        }
        if args.save_raw_actions:
            payload["raw_actions"] = actions.astype(float).tolist()
        args.save_json.parent.mkdir(parents=True, exist_ok=True)
        args.save_json.write_text(json.dumps(payload, indent=2), encoding="utf-8")
        print(f"saved json: {args.save_json}")


def franka_state_payload(franka_state):
    if franka_state is None:
        return None
    return {
        "robot_mode": franka_state.robot_mode,
        "q": franka_state.q.astype(float).tolist(),
        "current_errors": franka_state.current_errors,
        "last_motion_errors": franka_state.last_motion_errors,
    }


def print_action_summary(summary: dict) -> None:
    safe_preview = summary["safe_preview"]
    print(
        f"actions.shape={tuple(summary['shape'])} "
        f"min={summary['raw_min']:.6f} "
        f"max={summary['raw_max']:.6f} "
        f"mean={summary['raw_mean']:.6f}"
    )
    print(
        f"joint_velocity raw range=[{summary['joint_velocity_min']:.6f}, "
        f"{summary['joint_velocity_max']:.6f}] "
        f"absmax={summary['joint_velocity_absmax']:.6f}"
    )
    print(
        f"gripper raw range=[{summary['gripper_min']:.6f}, "
        f"{summary['gripper_max']:.6f}] "
        f"binary_open_count={summary['gripper_binary_open_count']}"
    )
    print(
        "safe first action preview: "
        f"joint_velocity={safe_preview['first_clipped_joint_velocity']} "
        f"gripper_binary={safe_preview['first_binary_gripper']}"
    )


if __name__ == "__main__":
    main()
