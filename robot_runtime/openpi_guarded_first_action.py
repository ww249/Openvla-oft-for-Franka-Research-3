#!/usr/bin/env python3
"""Preview or execute one guarded OpenPI DROID action on Franka.

Default mode prints the clipped first action and the safe_controls command.
Use --execute only when the workspace is clear and you are ready to type Y at
the C++ safety prompt.
"""

from __future__ import annotations

import argparse
import subprocess
from pathlib import Path

import numpy as np

from action_safety import summarize_droid_actions
from franka_state import DEFAULT_READ_STATE_BINARY, read_franka_state_once
from openpi_droid_dry_run import (
    make_observation,
    read_rgb_frame,
    wait_for_tcp_port,
)


DEFAULT_EXECUTOR = Path("safe_controls/build/tiny_joint_velocity_vector")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--prompt", required=True)
    parser.add_argument("--robot-host", default="192.168.0.110")
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--connect-timeout", type=float, default=10.0)
    parser.add_argument("--robot-state-timeout", type=float, default=5.0)
    parser.add_argument("--read-state-binary", type=Path, default=DEFAULT_READ_STATE_BINARY)
    parser.add_argument("--executor", type=Path, default=DEFAULT_EXECUTOR)
    parser.add_argument("--max-abs-joint-velocity", type=float, default=0.005)
    parser.add_argument("--duration", type=float, default=0.2)
    parser.add_argument("--execute", action="store_true")
    return parser.parse_args()


def run_policy(args: argparse.Namespace) -> np.ndarray:
    import functools
    import websockets.sync.client

    original_connect = websockets.sync.client.connect

    @functools.wraps(original_connect)
    def connect_without_keepalive(*connect_args, **kwargs):
        kwargs.setdefault("ping_interval", None)
        kwargs.setdefault("ping_timeout", None)
        return original_connect(*connect_args, **kwargs)

    websockets.sync.client.connect = connect_without_keepalive

    from openpi_client import websocket_client_policy

    wait_for_tcp_port(args.host, args.port, args.connect_timeout)
    franka_state = read_franka_state_once(
        args.robot_host,
        binary=args.read_state_binary,
        timeout_seconds=args.robot_state_timeout,
    )
    print(
        "franka state: "
        f"robot_mode={franka_state.robot_mode} "
        f"q={franka_state.q.astype(float).tolist()}"
    )
    frame = read_rgb_frame(args.camera, args.warmup)
    observation = make_observation(frame, args.prompt, joint_position=franka_state.q)

    client = websocket_client_policy.WebsocketClientPolicy(host=args.host, port=args.port)
    print("server metadata:", client.get_server_metadata())
    result = client.infer(observation)
    return np.asarray(result["actions"])


def build_executor_command(args: argparse.Namespace, dq: list[float]) -> list[str]:
    if not args.executor.exists():
        raise FileNotFoundError(f"executor not found: {args.executor}")
    return [
        str(args.executor),
        args.robot_host,
        *[f"{value:.9f}" for value in dq],
        f"{args.duration:.3f}",
    ]


def main() -> None:
    args = parse_args()
    if args.max_abs_joint_velocity <= 0 or args.max_abs_joint_velocity > 0.01:
        raise SystemExit("--max-abs-joint-velocity must be in (0, 0.01]")
    if args.duration < 0.1 or args.duration > 1.0:
        raise SystemExit("--duration must be in [0.1, 1.0]")

    actions = run_policy(args)
    summary = summarize_droid_actions(
        actions,
        max_abs_joint_velocity=args.max_abs_joint_velocity,
        gripper_threshold=0.5,
    )
    safe_preview = summary["safe_preview"]
    dq = safe_preview["first_clipped_joint_velocity"]
    command = build_executor_command(args, dq)

    print(
        f"actions.shape={tuple(summary['shape'])} "
        f"joint_absmax={summary['joint_velocity_absmax']:.6f} "
        f"gripper_binary={safe_preview['first_binary_gripper']}"
    )
    print(f"clipped first dq={dq}")
    print("executor command:")
    print(" ".join(command))

    if not args.execute:
        print("preview only; add --execute to run the guarded C++ executor")
        return

    subprocess.run(command, check=True)


if __name__ == "__main__":
    main()
