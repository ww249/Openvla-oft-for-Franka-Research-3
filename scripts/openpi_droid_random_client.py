#!/usr/bin/env python3
"""Smoke-test an OpenPI DROID policy server without a robot."""

from __future__ import annotations

import argparse

import numpy as np
from openpi_client import websocket_client_policy


def make_observation(prompt: str) -> dict:
    return {
        "observation/exterior_image_1_left": np.random.randint(
            256, size=(224, 224, 3), dtype=np.uint8
        ),
        "observation/wrist_image_left": np.random.randint(
            256, size=(224, 224, 3), dtype=np.uint8
        ),
        "observation/joint_position": np.zeros(7, dtype=np.float32),
        "observation/gripper_position": np.zeros(1, dtype=np.float32),
        "prompt": prompt,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--prompt", default="pick up the block")
    parser.add_argument("--steps", type=int, default=3)
    args = parser.parse_args()

    client = websocket_client_policy.WebsocketClientPolicy(
        host=args.host,
        port=args.port,
    )
    print("server metadata:", client.get_server_metadata())

    for step in range(args.steps):
        result = client.infer(make_observation(args.prompt))
        actions = np.asarray(result["actions"])
        print(
            f"step={step} actions.shape={actions.shape} "
            f"min={actions.min():.6f} max={actions.max():.6f}"
        )


if __name__ == "__main__":
    main()
