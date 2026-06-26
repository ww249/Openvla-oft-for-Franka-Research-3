#!/usr/bin/env python3
"""Send one camera-backed DROID observation to an OpenPI policy server.

This is a dry run: it never sends commands to Franka.
"""

from __future__ import annotations

import argparse
import functools

import cv2
import numpy as np


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--prompt", required=True)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--no-policy", action="store_true", help="Only capture and build the observation.")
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


def make_observation(exterior_rgb: np.ndarray, prompt: str) -> dict:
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
        "observation/joint_position": np.zeros(7, dtype=np.float32),
        "observation/gripper_position": np.zeros(1, dtype=np.float32),
        "prompt": prompt,
    }


def main() -> None:
    args = parse_args()
    frame = read_rgb_frame(args.camera, args.warmup)
    if args.no_policy:
        resized = cv2.resize(frame, (224, 224), interpolation=cv2.INTER_AREA)
        print(
            f"captured frame shape={frame.shape} dtype={frame.dtype}; "
            f"preview observation image shape={resized.shape} prompt={args.prompt!r}"
        )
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

    observation = make_observation(frame, args.prompt)
    client = websocket_client_policy.WebsocketClientPolicy(host=args.host, port=args.port)
    print("server metadata:", client.get_server_metadata())
    result = client.infer(observation)
    actions = np.asarray(result["actions"])
    print(
        f"actions.shape={actions.shape} "
        f"min={actions.min():.6f} max={actions.max():.6f} mean={actions.mean():.6f}"
    )


if __name__ == "__main__":
    main()
