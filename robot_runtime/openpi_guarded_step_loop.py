#!/usr/bin/env python3
"""Run a small manually confirmed OpenPI guarded step loop."""

from __future__ import annotations

import argparse
import json
import subprocess
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from action_safety import summarize_droid_actions
from franka_state import DEFAULT_READ_STATE_BINARY, read_franka_state_once
from openpi_droid_dry_run import make_observation, read_rgb_frame
from openpi_guarded_first_action import (
    DEFAULT_EXECUTOR,
    build_executor_command_values,
    create_policy_client,
    make_guarded_step_payload,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--camera", type=int, required=True)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--prompt", required=True)
    parser.add_argument("--robot-host", default="192.168.0.110")
    parser.add_argument("--steps", type=int, default=3)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--connect-timeout", type=float, default=10.0)
    parser.add_argument("--robot-state-timeout", type=float, default=5.0)
    parser.add_argument("--read-state-binary", type=Path, default=DEFAULT_READ_STATE_BINARY)
    parser.add_argument("--executor", type=Path, default=DEFAULT_EXECUTOR)
    parser.add_argument("--max-abs-joint-velocity", type=float, default=0.005)
    parser.add_argument("--duration", type=float, default=0.2)
    parser.add_argument("--log-json", type=Path, default=Path("dryrun_logs/openpi_guarded_step_loop.json"))
    parser.add_argument("--preview-only", action="store_true")
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> None:
    if args.steps < 1 or args.steps > 10:
        raise SystemExit("--steps must be in [1, 10]")
    if args.max_abs_joint_velocity <= 0 or args.max_abs_joint_velocity > 0.01:
        raise SystemExit("--max-abs-joint-velocity must be in (0, 0.01]")
    if args.duration < 0.1 or args.duration > 1.0:
        raise SystemExit("--duration must be in [0.1, 1.0]")
    if not args.preview_only and not args.executor.exists():
        raise SystemExit(f"executor not found: {args.executor}")


def main() -> None:
    args = parse_args()
    validate_args(args)

    client = create_policy_client(args.host, args.port, args.connect_timeout)
    print("server metadata:", client.get_server_metadata())

    log_payload = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "prompt": args.prompt,
        "robot_host": args.robot_host,
        "camera": args.camera,
        "max_abs_joint_velocity": args.max_abs_joint_velocity,
        "duration": args.duration,
        "preview_only": args.preview_only,
        "steps": [],
    }

    for step_index in range(1, args.steps + 1):
        print(f"\n=== guarded step {step_index}/{args.steps} ===")
        state_before = read_franka_state_once(
            args.robot_host,
            binary=args.read_state_binary,
            timeout_seconds=args.robot_state_timeout,
        )
        q_before = state_before.q.astype(float).tolist()
        print(f"q_before={q_before}")

        frame = read_rgb_frame(args.camera, args.warmup)
        observation = make_observation(frame, args.prompt, joint_position=state_before.q)
        result = client.infer(observation)
        actions = np.asarray(result["actions"])
        summary = summarize_droid_actions(
            actions,
            max_abs_joint_velocity=args.max_abs_joint_velocity,
            gripper_threshold=0.5,
        )
        safe_preview = summary["safe_preview"]
        dq = safe_preview["first_clipped_joint_velocity"]
        command = build_executor_command_values(
            executor=args.executor,
            robot_host=args.robot_host,
            dq=dq,
            duration=args.duration,
        )

        print(
            f"actions.shape={tuple(summary['shape'])} "
            f"joint_absmax={summary['joint_velocity_absmax']:.6f} "
            f"gripper_binary={safe_preview['first_binary_gripper']}"
        )
        print(f"clipped first dq={dq}")
        print("executor command:")
        print(" ".join(command))

        q_after = None
        returncode = None
        if args.preview_only:
            print("preview only; not executing this step")
        else:
            completed = subprocess.run(command, check=False)
            returncode = completed.returncode
            if returncode != 0:
                print(f"executor exited with {returncode}; stopping loop")
                log_payload["steps"].append(
                    make_guarded_step_payload(
                        step_index=step_index,
                        prompt=args.prompt,
                        q_before=q_before,
                        action_summary=summary,
                        command=command,
                        q_after=None,
                        executor_returncode=returncode,
                    )
                )
                break
            state_after = read_franka_state_once(
                args.robot_host,
                binary=args.read_state_binary,
                timeout_seconds=args.robot_state_timeout,
            )
            q_after = state_after.q.astype(float).tolist()
            print(f"q_after={q_after}")

        log_payload["steps"].append(
            make_guarded_step_payload(
                step_index=step_index,
                prompt=args.prompt,
                q_before=q_before,
                action_summary=summary,
                command=command,
                q_after=q_after,
                executor_returncode=returncode,
            )
        )

    args.log_json.parent.mkdir(parents=True, exist_ok=True)
    args.log_json.write_text(json.dumps(log_payload, indent=2), encoding="utf-8")
    print(f"\nsaved json: {args.log_json}")


if __name__ == "__main__":
    main()
