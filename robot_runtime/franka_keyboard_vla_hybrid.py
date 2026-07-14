#!/usr/bin/env python3
"""Hybrid manual keyboard control with VLA handover.

Manual mode is the existing safe_controls keyboard controller. Press `v` in
manual mode to stop Cartesian control and run one OpenVLA policy rollout from
the current robot/camera state. When the VLA rollout ends, this wrapper returns
to manual mode.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import threading
import time
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_ROBOT_HOST = "192.168.0.110"
DEFAULT_INPUT_DEVICE = "/dev/input/by-path/platform-i8042-serio-0-event-kbd"
VLA_REQUESTED_EXIT_CODE = 20
SUDO_KEEPALIVE_SECONDS = 60.0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Manual Franka keyboard control with VLA handover.")
    parser.add_argument("--robot-host", default=DEFAULT_ROBOT_HOST)
    parser.add_argument("--linear-velocity", type=float, default=0.045)
    parser.add_argument("--watchdog-ms", type=int, default=120)
    parser.add_argument("--payload-mass", type=float, default=0.0)
    parser.add_argument("--input-device", default=DEFAULT_INPUT_DEVICE)
    parser.add_argument("--state-jsonl", type=Path, default=Path("datasets/live/franka_hybrid_state.jsonl"))
    parser.add_argument("--reset-config", type=Path, default=Path("safe_controls/config/franka_reset_default_q.txt"))
    parser.add_argument("--manual-record-root", type=Path, default=Path("datasets/live"))
    parser.add_argument("--vla-record-root", type=Path, default=Path("robot_runtime/test_runs/hybrid_vla"))
    parser.add_argument("--record-every-step", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--remote-checkpoint", default="easy50000")
    parser.add_argument("--local-port", type=int, default=18778)
    parser.add_argument("--server-url", default=None)
    parser.add_argument("--ssh-tunnel", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--ssh-connect-retries", type=int, default=5)
    parser.add_argument("--max-steps", type=int, default=120)
    parser.add_argument("--max-velocity-trans", type=float, default=None)
    parser.add_argument("--max-delta-trans", type=float, default=0.0045)
    parser.add_argument("--action-scale", type=float, default=1.0)
    parser.add_argument("--replan-steps", type=int, default=2)
    parser.add_argument("--camera-warmup-seconds", type=float, default=3.0)
    parser.add_argument("--executor-max-runtime", type=float, default=1200.0)
    parser.add_argument("--temporal-mode", choices=["latest", "open_loop", "temporal_ensemble"], default="temporal_ensemble")
    parser.add_argument("--ensemble-decay", type=float, default=0.6)
    parser.add_argument("--gripper-open-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-close-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-release-lockout-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--restart-remote-server", action="store_true")
    parser.add_argument("--start-remote-server", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--skip-sudo-v", action="store_true")
    return parser.parse_args()


def build_required_binaries() -> None:
    needed = [
        ROOT / "safe_controls" / "build" / "keyboard_cartesian_velocity",
        ROOT / "safe_controls" / "build" / "policy_cartesian_velocity_stream",
        ROOT / "safe_controls" / "build" / "reset_to_default_pose",
        ROOT / "safe_controls" / "build" / "recover_errors",
    ]
    if all(path.exists() for path in needed):
        return
    subprocess.run(["cmake", "-S", "safe_controls", "-B", "safe_controls/build"], cwd=ROOT, check=True)
    subprocess.run(
        ["cmake", "--build", "safe_controls/build", "--target", "keyboard_cartesian_velocity", "-j2"],
        cwd=ROOT,
        check=True,
    )
    subprocess.run(
        ["cmake", "--build", "safe_controls/build", "--target", "policy_cartesian_velocity_stream", "-j2"],
        cwd=ROOT,
        check=True,
    )
    subprocess.run(
        ["cmake", "--build", "safe_controls/build", "--target", "reset_to_default_pose", "-j2"],
        cwd=ROOT,
        check=True,
    )
    subprocess.run(
        ["cmake", "--build", "safe_controls/build", "--target", "recover_errors", "-j2"],
        cwd=ROOT,
        check=True,
    )


def refresh_sudo(args: argparse.Namespace) -> None:
    if args.skip_sudo_v:
        return
    subprocess.run(["sudo", "-v"], check=True)


def start_sudo_keepalive(args: argparse.Namespace) -> threading.Event:
    stop_event = threading.Event()
    if args.skip_sudo_v:
        return stop_event

    def keepalive() -> None:
        while not stop_event.wait(SUDO_KEEPALIVE_SECONDS):
            subprocess.run(["sudo", "-n", "-v"], cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    thread = threading.Thread(target=keepalive, name="sudo-keepalive", daemon=True)
    thread.start()
    return stop_event


def run_manual(args: argparse.Namespace) -> int:
    refresh_sudo(args)
    args.state_jsonl.parent.mkdir(parents=True, exist_ok=True)
    cmd = [
        "sudo",
        "-n",
        str(ROOT / "safe_controls" / "build" / "keyboard_cartesian_velocity"),
        args.robot_host,
        f"{args.linear_velocity:g}",
        str(args.watchdog_ms),
        f"{args.payload_mass:g}",
        args.input_device,
        str(args.state_jsonl),
    ]
    print("\n手动控制模式")
    print("按 v：从当前位置切到 VLA；按 q：退出；其他 w/a/s/d/r/f/g/o/p 等键保持原功能。")
    print("$ " + " ".join(cmd), flush=True)
    return subprocess.run(cmd, cwd=ROOT).returncode


def run_vla(args: argparse.Namespace) -> int:
    args.vla_record_root.mkdir(parents=True, exist_ok=True)
    cmd = [
        sys.executable,
        str(ROOT / "robot_runtime" / "franka_vla_interactive.py"),
        "--remote-checkpoint",
        args.remote_checkpoint,
        "--local-port",
        str(args.local_port),
        "--ssh-connect-retries",
        str(args.ssh_connect_retries),
        "--auto-start",
        "--max-steps",
        str(args.max_steps),
        "--max-delta-trans",
        f"{args.max_delta_trans:g}",
        "--action-scale",
        f"{args.action_scale:g}",
        "--replan-steps",
        str(args.replan_steps),
        "--camera-warmup-seconds",
        f"{args.camera_warmup_seconds:g}",
        "--executor-max-runtime",
        f"{args.executor_max_runtime:g}",
        "--temporal-mode",
        args.temporal_mode,
        "--ensemble-decay",
        f"{args.ensemble_decay:g}",
        "--state-jsonl",
        str(args.state_jsonl),
        "--keep-state-jsonl",
        "--record-root",
        str(args.vla_record_root),
    ]
    if args.record_every_step:
        cmd.append("--record-every-step")
    else:
        cmd.append("--no-record-every-step")
    if args.max_velocity_trans is not None:
        cmd.extend(["--max-velocity-trans", f"{args.max_velocity_trans:g}"])
    if not args.start_remote_server:
        cmd.append("--no-start-remote-server")
    if args.server_url is not None:
        cmd.extend(["--server-url", args.server_url])
    if not args.ssh_tunnel:
        cmd.append("--no-ssh-tunnel")
    if args.restart_remote_server:
        cmd.append("--restart-remote-server")
    if args.skip_sudo_v:
        cmd.append("--skip-sudo-v")
    print("\nVLA 接管模式")
    print("VLA 运行时按 q 可停止；结束后会回到手动控制。")
    print("$ " + " ".join(cmd), flush=True)
    return subprocess.run(cmd, cwd=ROOT).returncode


def run_reset(args: argparse.Namespace) -> int:
    refresh_sudo(args)
    cmd = [
        "sudo",
        "-n",
        str(ROOT / "safe_controls" / "build" / "reset_to_default_pose"),
        args.robot_host,
        str(args.reset_config),
    ]
    print("\n恢复默认位姿")
    print("当前 Cartesian 控制无法启动，通常是机械臂接近奇异位姿。")
    print("将执行 joint-space reset，执行前确认工作空间清空、急停可触达。")
    print("$ " + " ".join(cmd), flush=True)
    return subprocess.run(cmd, cwd=ROOT, input="Y\n", text=True).returncode


def run_recovery(args: argparse.Namespace) -> int:
    refresh_sudo(args)
    cmd = [
        "sudo",
        "-n",
        str(ROOT / "safe_controls" / "build" / "recover_errors"),
        args.robot_host,
    ]
    print("\n恢复 Franka Reflex/Error 状态")
    print("$ " + " ".join(cmd), flush=True)
    return subprocess.run(cmd, cwd=ROOT).returncode


def ask_reset_after_manual_failure(code: int) -> bool:
    if not sys.stdin.isatty():
        return False
    print(f"\n手动控制启动/运行失败，返回码 {code}。")
    print("如果日志里有 `cannot start at singular pose`，需要先恢复默认位姿。")
    choice = input("输入 Y 执行 reset 后重试；直接回车退出: ").strip().lower()
    return choice == "y"


def main() -> None:
    args = parse_args()
    build_required_binaries()
    refresh_sudo(args)
    sudo_stop = start_sudo_keepalive(args)
    try:
        while True:
            code = run_manual(args)
            if code == VLA_REQUESTED_EXIT_CODE:
                vla_code = run_vla(args)
                if vla_code == 0:
                    print("VLA finished; returning to manual mode.", flush=True)
                else:
                    print(
                        f"VLA exited with code {vla_code}; returning to manual mode. "
                        "如果日志是 SSH banner/tunnel 错误，优先检查服务器或改用已建立的本地 tunnel。",
                        flush=True,
                    )
                continue
            if code == 0:
                print("Manual control exited.", flush=True)
                return
            if ask_reset_after_manual_failure(code):
                reset_code = run_reset(args)
                if reset_code == 0:
                    print("Reset finished; retrying manual mode.", flush=True)
                    continue
                print(f"Reset failed with code {reset_code}.", flush=True)
                raise SystemExit(reset_code)
            if code == 2:
                recovery_code = run_recovery(args)
                if recovery_code == 0:
                    print("Recovery finished; retrying manual mode.", flush=True)
                    continue
                print(f"Recovery failed with code {recovery_code}.", flush=True)
            print(f"Manual control exited with code {code}.", flush=True)
            raise SystemExit(code)
    finally:
        sudo_stop.set()


if __name__ == "__main__":
    main()
