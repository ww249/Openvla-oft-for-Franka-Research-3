#!/usr/bin/env python3
"""Interactive Franka + OpenVLA-OFT real-robot launcher."""

from __future__ import annotations

import argparse
import getpass
import json
import os
import select
import shutil
import socket
import socketserver
import subprocess
import sys
import termios
import threading
import time
import tty
import shlex
from contextlib import contextmanager
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path
from urllib.parse import urlsplit, urlunsplit
from typing import Any

import cv2
import numpy as np

from openvla_franka_runtime import (
    ActionChunkPlanner,
    ActionPostProcessor,
    CommandExecutor,
    MockPolicyClient,
    OpenVlaPolicyClient,
    SafetyConfig,
    gripper_label,
    prepare_policy_image_rgb,
    read_proprio,
    summarize_chunk,
)


DEFAULT_PROMPT = "pick up the banana and place it into the plate"
DEFAULT_ROBOT_HOST = "192.168.0.110"
DEFAULT_REMOTE_HOST = "connect.weste.seetacloud.com"
DEFAULT_REMOTE_PORT = 23845
DEFAULT_REMOTE_USER = "root"
DEFAULT_REMOTE_ROOT = "/root/autodl-tmp/openvla-for-franka3"
DEFAULT_LOCAL_PORT = 18777
DEFAULT_STATE_JSONL = Path("datasets/live/franka_vla_state.jsonl")
DEFAULT_LOG_JSONL = Path("dryrun_logs/franka_vla_interactive.jsonl")
DEFAULT_RECORD_ROOT = Path("robot_runtime/test_runs")
EASY_UNNORM_KEY = "franka3_banana_plate_easy_success"
HARD_UNNORM_KEY = "franka3_banana_plate_hard_success_eval_split"

EASY_CKPT = (
    "checkpoints/openvla_oft_franka3_easy_no_noops/"
    "openvla-7b+franka3_banana_plate_easy_success+b4+lr-0.0005+lora-r32+dropout-0.0"
    "--image_aug--franka3--banana_plate--easy--no_noops--parallel_dec--16_acts_chunk"
    "--continuous_acts--L1_regression--3rd_person_img--proprio_state--50000_chkpt"
)
HARD_80000_CKPT = (
    "checkpoints/openvla_oft_franka3_hard_eval_split_from_easy_no_noops/"
    "openvla-7b-franka3-banana-plate-hard-eval-split-from-easy-50000-no-noops--80000_chkpt"
)


class CameraStream:
    def __init__(
        self,
        index: int,
        width: int,
        height: int,
        warmup: int,
        *,
        warmup_seconds: float = 0.0,
        mock: bool = False,
    ) -> None:
        self.index = index
        self.width = width
        self.height = height
        self.warmup = warmup
        self.warmup_seconds = max(0.0, float(warmup_seconds))
        self.mock = mock
        self.cap: cv2.VideoCapture | None = None

    def __enter__(self) -> "CameraStream":
        if self.mock:
            return self
        self.cap = cv2.VideoCapture(self.index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"failed to open /dev/video{self.index}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        warmup_start = time.monotonic()
        frames = 0
        min_frames = max(1, self.warmup)
        while frames < min_frames or time.monotonic() - warmup_start < self.warmup_seconds:
            self.cap.read()
            frames += 1
        print(
            f"camera warmup finished: /dev/video{self.index}, frames={frames}, "
            f"seconds={time.monotonic() - warmup_start:.2f}",
            flush=True,
        )
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.cap is not None:
            self.cap.release()
            self.cap = None

    def read_rgb(self) -> np.ndarray:
        if self.mock:
            image = np.zeros((224, 224, 3), dtype=np.uint8)
            image[:, :, 1] = 70
            image[72:158, 82:154, :] = [230, 205, 40]
            return image
        if self.cap is None:
            raise RuntimeError("camera is not open")
        ok, frame = self.cap.read()
        if not ok or frame is None:
            raise RuntimeError(f"failed to read frame from /dev/video{self.index}")
        return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)


@contextmanager
def raw_terminal():
    if not sys.stdin.isatty():
        yield
        return
    old = termios.tcgetattr(sys.stdin.fileno())
    try:
        tty.setcbreak(sys.stdin.fileno())
        yield
    finally:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old)


def key_monitor(stop_event: threading.Event) -> None:
    if not sys.stdin.isatty():
        while not stop_event.is_set():
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not ready:
                continue
            key = sys.stdin.read(1)
            if key in {"q", "\x03"}:
                stop_event.set()
                print("\n收到 q：正在停止 VLA 任务。", flush=True)
                return
        return
    with raw_terminal():
        while not stop_event.is_set():
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not ready:
                continue
            key = sys.stdin.read(1)
            if key in {"q", "\x03"}:
                stop_event.set()
                print("\n收到 q：正在停止 VLA 任务。", flush=True)
                return


def local_port_is_listening(port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.settimeout(0.2)
        return sock.connect_ex(("127.0.0.1", port)) == 0


class ForwardServer(socketserver.ThreadingTCPServer):
    daemon_threads = True
    allow_reuse_address = True


def make_forward_handler(transport, remote_host: str, remote_port: int):
    class Handler(socketserver.BaseRequestHandler):
        def handle(self) -> None:
            try:
                chan = transport.open_channel(
                    "direct-tcpip",
                    (remote_host, remote_port),
                    self.request.getpeername(),
                    timeout=20.0,
                )
            except Exception as exc:
                print(f"SSH tunnel channel failed: {exc}", file=sys.stderr)
                return
            if chan is None:
                return
            while True:
                readable, _, _ = select.select([self.request, chan], [], [], 1.0)
                if self.request in readable:
                    data = self.request.recv(65536)
                    if not data:
                        break
                    chan.send(data)
                if chan in readable:
                    data = chan.recv(65536)
                    if not data:
                        break
                    self.request.send(data)
            chan.close()

    return Handler


class RemotePolicyServer:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.client = None
        self.forward_server: ForwardServer | None = None
        self.forward_thread: threading.Thread | None = None

    def __enter__(self) -> "RemotePolicyServer":
        if not self.args.start_remote_server and not self.args.ssh_tunnel:
            if self.args.wait_server:
                wait_for_http_health(health_url_for_server_url(self.args.server_url), timeout=self.args.server_wait_seconds)
            return self
        try:
            import paramiko
        except ImportError as exc:
            raise RuntimeError("paramiko is required for --start-remote-server or --ssh-tunnel") from exc

        password = self.args.remote_password or os.environ.get(self.args.remote_password_env)
        if password is None:
            password = getpass.getpass("服务器 SSH 密码: ")

        print(
            f"连接策略服务器 SSH: {self.args.remote_user}@{self.args.remote_host}:{self.args.remote_port}",
            flush=True,
        )
        last_error = None
        for attempt in range(1, self.args.ssh_connect_retries + 1):
            self.client = paramiko.SSHClient()
            self.client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
            try:
                self.client.connect(
                    hostname=self.args.remote_host,
                    port=self.args.remote_port,
                    username=self.args.remote_user,
                    password=password,
                    timeout=20,
                    banner_timeout=30,
                    auth_timeout=20,
                )
                break
            except Exception as exc:
                last_error = exc
                try:
                    self.client.close()
                except Exception:
                    pass
                self.client = None
                if attempt >= self.args.ssh_connect_retries:
                    raise
                wait_s = min(2.0 * attempt, 8.0)
                print(
                    f"SSH 连接失败({attempt}/{self.args.ssh_connect_retries}): "
                    f"{type(exc).__name__}: {exc}; {wait_s:g}s 后重试",
                    flush=True,
                )
                time.sleep(wait_s)
        if self.client is None:
            raise RuntimeError(f"SSH connection failed: {last_error}")
        print("SSH 已连接。", flush=True)
        transport = self.client.get_transport()
        if transport is not None:
            transport.set_keepalive(15)
        self.check_ssh_channels()
        if self.args.start_remote_server:
            self.install_server_wrapper()
            self.start_server_process()
        if self.args.ssh_tunnel:
            self.start_tunnel()
        if self.args.wait_server:
            wait_for_http_health(f"http://127.0.0.1:{self.args.local_port}/health", timeout=self.args.server_wait_seconds)
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.forward_server is not None:
            self.forward_server.shutdown()
            self.forward_server.server_close()
        if self.forward_thread is not None:
            self.forward_thread.join(timeout=2.0)
        if self.client is not None:
            self.client.close()

    def check_ssh_channels(self) -> None:
        if self.client is None:
            return
        transport = self.client.get_transport()
        if transport is None:
            raise RuntimeError("SSH transport is unavailable")
        print("检查 SSH 远程命令通道...", flush=True)
        try:
            chan = transport.open_session(timeout=8.0)
            chan.close()
        except Exception as exc:
            raise RuntimeError(
                "SSH 登录成功，但服务器无法打开远程命令/SFTP/tunnel 通道。"
                "当前不能启动或访问 OpenVLA policy server；请先在 SeetaCloud 后台重启服务器实例，"
                "然后重新运行本程序。"
            ) from exc
        print("SSH 远程命令通道正常。", flush=True)

    def remote_checkpoint(self) -> str:
        if self.args.remote_checkpoint == "easy50000":
            return f"{self.args.remote_root}/{EASY_CKPT}"
        if self.args.remote_checkpoint == "hard80000":
            return f"{self.args.remote_root}/{HARD_80000_CKPT}"
        return self.args.remote_checkpoint

    def install_server_wrapper(self) -> None:
        if self.client is None:
            return
        local = Path(__file__).with_name("openvla_policy_server.py")
        remote = f"{self.args.remote_root}/scripts/franka_openvla_policy_server.py"
        print(f"上传策略服务脚本: {remote}", flush=True)
        sftp = self.client.open_sftp()
        try:
            sftp.put(str(local), remote)
            sftp.chmod(remote, 0o755)
        finally:
            sftp.close()
        print("策略服务脚本已上传。", flush=True)

    def start_server_process(self) -> None:
        if self.client is None:
            return
        ckpt = self.remote_checkpoint()
        unnorm_key = effective_unnorm_key(self.args)
        log = f"{self.args.remote_root}/logs/franka_openvla_{self.args.remote_checkpoint}.log"
        action = "重启" if self.args.restart_remote_server else "启动/复用"
        print(f"{action}远程 OpenVLA policy server: {self.args.remote_checkpoint}", flush=True)
        restart_block = (
            "PIDFILE=\"$ROOT/logs/franka_openvla_policy_server.pid\"\n"
            "if [ -f \"$PIDFILE\" ]; then\n"
            "  old_pid=$(cat \"$PIDFILE\" 2>/dev/null || true)\n"
            "  if [ -n \"$old_pid\" ] && kill -0 \"$old_pid\" 2>/dev/null; then\n"
            "    kill \"$old_pid\" 2>/dev/null || true\n"
            "    sleep 2\n"
            "  fi\n"
            "fi"
            if self.args.restart_remote_server
            else ":"
        )
        cmd = f"""
set -e
ROOT={shell_quote(self.args.remote_root)}
source "$ROOT/env.sh"
cd "$ROOT/openvla-oft"
mkdir -p "$ROOT/logs"
{restart_block}
PIDFILE="$ROOT/logs/franka_openvla_policy_server.pid"
start_server=1
if [ "{int(self.args.restart_remote_server)}" = "0" ] && [ -f "$PIDFILE" ]; then
  old_pid=$(cat "$PIDFILE" 2>/dev/null || true)
  if [ -n "$old_pid" ] && kill -0 "$old_pid" 2>/dev/null; then
    start_server=0
    echo "policy server already running pid=$old_pid on port {self.args.remote_policy_port}"
  fi
fi
if [ "$start_server" = "1" ]; then
  nohup python "$ROOT/scripts/franka_openvla_policy_server.py" \\
    --host 127.0.0.1 \\
    --port {self.args.remote_policy_port} \\
    --checkpoint {shell_quote(ckpt)} \\
    --unnorm-key {shell_quote(unnorm_key)} \\
    > {shell_quote(log)} 2>&1 &
  echo $! > "$ROOT/logs/franka_openvla_policy_server.pid"
  echo "started policy server pid=$(cat "$ROOT/logs/franka_openvla_policy_server.pid")"
fi
"""
        try:
            _, stdout, stderr = self.client.exec_command(f"bash -lc {shlex.quote(cmd)}", timeout=20)
            stdout.channel.settimeout(30.0)
            stderr.channel.settimeout(30.0)
            out = stdout.read().decode("utf-8", "replace").strip()
            err = stderr.read().decode("utf-8", "replace").strip()
        except socket.timeout as exc:
            raise RuntimeError(
                "远程启动命令超时。通常是服务器 SSH 通道或旧 policy server 卡住了；"
                "请先在服务器后台重启实例，或手动清理旧 franka_openvla_policy_server.py 进程。"
            ) from exc
        if out:
            print(out)
        if err:
            print(err, file=sys.stderr)
        print("远程 policy server 启动命令已返回。", flush=True)

    def start_tunnel(self) -> None:
        if self.client is None:
            return
        if local_port_is_listening(self.args.local_port):
            raise RuntimeError(
                f"local port 127.0.0.1:{self.args.local_port} is already in use. "
                "Stop the old franka_vla_interactive process or choose another --local-port."
            )
        transport = self.client.get_transport()
        if transport is None:
            raise RuntimeError("SSH transport is unavailable")
        handler = make_forward_handler(transport, "127.0.0.1", self.args.remote_policy_port)
        self.forward_server = ForwardServer(("127.0.0.1", self.args.local_port), handler)
        self.forward_thread = threading.Thread(target=self.forward_server.serve_forever, daemon=True)
        self.forward_thread.start()
        print(f"SSH tunnel: 127.0.0.1:{self.args.local_port} -> server:127.0.0.1:{self.args.remote_policy_port}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--robot-host", default=DEFAULT_ROBOT_HOST)
    parser.add_argument("--camera", type=int, default=4)
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--warmup", type=int, default=10)
    parser.add_argument("--camera-warmup-seconds", type=float, default=3.0)
    parser.add_argument("--prompt", default=DEFAULT_PROMPT)
    parser.add_argument("--server-url", default=None)
    parser.add_argument("--unnorm-key", default="auto")
    parser.add_argument("--state-jsonl", type=Path, default=DEFAULT_STATE_JSONL)
    parser.add_argument(
        "--keep-state-jsonl",
        action="store_true",
        help="Do not delete an existing state JSONL before starting the policy executor.",
    )
    parser.add_argument("--log-jsonl", type=Path, default=DEFAULT_LOG_JSONL)
    parser.add_argument("--record-root", type=Path, default=None, help="Save per-test camera frames and metadata under this directory.")
    parser.add_argument(
        "--record-every-step",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="When recording, save camera/policy frames and proprio for every executed control step.",
    )
    parser.add_argument("--reset-config", type=Path, default=Path("safe_controls/config/franka_reset_default_q.txt"))
    parser.add_argument("--max-steps", type=int, default=240)
    parser.add_argument("--control-hz", type=float, default=10.0)
    parser.add_argument("--replan-steps", type=int, default=2)
    parser.add_argument("--temporal-mode", choices=["latest", "open_loop", "temporal_ensemble"], default="temporal_ensemble")
    parser.add_argument("--ensemble-decay", type=float, default=0.6)
    parser.add_argument("--trans-deadband", type=float, default=0.0005)
    parser.add_argument("--rot-deadband", type=float, default=0.002)
    parser.add_argument("--gripper-deadband", type=float, default=0.2)
    parser.add_argument("--max-delta-trans", type=float, default=0.0045)
    parser.add_argument(
        "--action-scale",
        type=float,
        default=1.0,
        help="Scale dx/dy/dz after policy post-processing and before execution.",
    )
    parser.add_argument("--max-delta-rot", type=float, default=0.050)
    parser.add_argument("--max-velocity-trans", type=float, default=0.045)
    parser.add_argument("--max-velocity-rot", type=float, default=0.40)
    parser.add_argument("--open-threshold", type=float, default=0.2)
    parser.add_argument("--close-threshold", type=float, default=-0.2)
    parser.add_argument("--gripper-open-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-close-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-release-lockout-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--policy-timeout", type=float, default=30.0)
    parser.add_argument("--policy-request-retries", type=int, default=3)
    parser.add_argument("--policy-retry-delay", type=float, default=0.75)
    parser.add_argument("--executor-max-runtime", type=float, default=1200.0)
    parser.add_argument("--mock-policy", action="store_true")
    parser.add_argument("--mock-camera", action="store_true")
    parser.add_argument("--mock-proprio", action="store_true")
    parser.add_argument("--dry-run", action="store_true", help="Do not start libfranka executor.")
    parser.add_argument("--auto-start", action="store_true", help="Start one VLA task immediately, useful for dry-run tests.")
    parser.add_argument("--skip-sudo-v", action="store_true")
    parser.add_argument("--start-remote-server", action="store_true", default=True)
    parser.add_argument("--no-start-remote-server", dest="start_remote_server", action="store_false")
    parser.add_argument("--ssh-tunnel", action="store_true", default=True)
    parser.add_argument("--no-ssh-tunnel", dest="ssh_tunnel", action="store_false")
    parser.add_argument("--wait-server", action="store_true", default=True)
    parser.add_argument("--no-wait-server", dest="wait_server", action="store_false")
    parser.add_argument("--server-wait-seconds", type=float, default=180.0)
    parser.add_argument("--restart-remote-server", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--local-port", type=int, default=DEFAULT_LOCAL_PORT)
    parser.add_argument("--remote-host", default=DEFAULT_REMOTE_HOST)
    parser.add_argument("--remote-port", type=int, default=DEFAULT_REMOTE_PORT)
    parser.add_argument("--remote-user", default=DEFAULT_REMOTE_USER)
    parser.add_argument("--remote-password", help="Prefer FRANKA_VLA_SSH_PASSWORD env var or interactive prompt.")
    parser.add_argument("--remote-password-env", default="FRANKA_VLA_SSH_PASSWORD")
    parser.add_argument("--remote-root", default=DEFAULT_REMOTE_ROOT)
    parser.add_argument("--remote-policy-port", type=int, default=8777)
    parser.add_argument("--ssh-connect-retries", type=int, default=5)
    parser.add_argument("--remote-checkpoint", default="easy50000", help="easy50000, hard80000, or an absolute checkpoint path.")
    args = parser.parse_args()
    if args.server_url is None:
        args.server_url = f"http://127.0.0.1:{args.local_port}/act"
    return args


def main() -> None:
    args = parse_args()
    args.unnorm_key = effective_unnorm_key(args)
    args.state_jsonl.parent.mkdir(parents=True, exist_ok=True)
    args.log_jsonl.parent.mkdir(parents=True, exist_ok=True)
    if args.record_root is not None:
        args.record_root.mkdir(parents=True, exist_ok=True)
    build_required_binaries()
    print_header(args)
    if not args.dry_run and not args.skip_sudo_v:
        subprocess.run(["sudo", "-v"], check=True)

    with RemotePolicyServer(args):
        if args.auto_start:
            reason = run_vla_task(args)
            if reason in {"policy_error", "executor_error", "executor_error_during_stop"}:
                raise SystemExit(2)
            return
        while True:
            print("\n操作: r=恢复默认位置, s=开始VLA任务, q=退出")
            choice = input("> ").strip().lower()
            if choice == "r":
                run_reset(args)
            elif choice == "s":
                run_vla_task(args)
            elif choice == "q":
                return
            else:
                print("未知输入。")


def print_header(args: argparse.Namespace) -> None:
    print("\nFranka OpenVLA 实机部署")
    print(f"任务: {args.prompt}")
    print(f"机器人: {args.robot_host}")
    print(f"相机: /dev/video{args.camera}")
    print(f"策略: {args.remote_checkpoint}, {args.temporal_mode}, replan_steps={args.replan_steps}")
    print("运行 VLA 时按 q 可强制停止任务。")
    print("确认 Franka Desk Ready、FCI active、急停可触达后再开始。")


def build_required_binaries() -> None:
    needed = [
        Path("safe_controls/build/reset_to_default_pose"),
        Path("safe_controls/build/policy_cartesian_velocity_stream"),
    ]
    if all(path.exists() for path in needed):
        return
    subprocess.run(["cmake", "-S", "safe_controls", "-B", "safe_controls/build"], check=True)
    subprocess.run(["cmake", "--build", "safe_controls/build", "--target", "reset_to_default_pose", "-j2"], check=True)
    subprocess.run(["cmake", "--build", "safe_controls/build", "--target", "policy_cartesian_velocity_stream", "-j2"], check=True)


def run_reset(args: argparse.Namespace) -> None:
    if args.dry_run:
        print("dry-run: 跳过真实复位。")
        return
    cmd = [
        "sudo",
        "-n",
        "safe_controls/build/reset_to_default_pose",
        args.robot_host,
        str(args.reset_config),
    ]
    print("开始恢复默认位置；自动发送安全确认 Y。")
    subprocess.run(cmd, input="Y\n", text=True, check=False)


def run_vla_task(args: argparse.Namespace) -> str:
    config = SafetyConfig(
        control_hz=args.control_hz,
        replan_steps=args.replan_steps,
        trans_deadband=args.trans_deadband,
        rot_deadband=args.rot_deadband,
        gripper_deadband=args.gripper_deadband,
        max_delta_trans=args.max_delta_trans,
        max_delta_rot=args.max_delta_rot,
        max_velocity_trans=args.max_velocity_trans,
        max_velocity_rot=args.max_velocity_rot,
        open_threshold=args.open_threshold,
        close_threshold=args.close_threshold,
    )
    post = ActionPostProcessor(config)
    planner = ActionChunkPlanner(args.temporal_mode, replan_steps=args.replan_steps, ensemble_decay=args.ensemble_decay)
    policy = (
        MockPolicyClient(chunk=config.expected_chunk)
        if args.mock_policy
        else OpenVlaPolicyClient(
            args.server_url,
            timeout=args.policy_timeout,
            prompt=args.prompt,
            unnorm_key=args.unnorm_key,
            center_crop=True,
            request_retries=args.policy_request_retries,
            retry_delay=args.policy_retry_delay,
        )
    )
    executor_cmd = (
        None
        if args.dry_run
        else "sudo -n safe_controls/build/policy_cartesian_velocity_stream "
        f"{args.robot_host} {args.state_jsonl} {args.executor_max_runtime:g}"
    )
    if not args.dry_run and not args.keep_state_jsonl and args.state_jsonl.exists():
        args.state_jsonl.unlink()
    stop_event = threading.Event()
    key_thread = threading.Thread(target=key_monitor, args=(stop_event,), daemon=True)
    record_dir = create_record_dir(args)
    frame_dir = None
    observation_stream = None
    chunk_stream = None
    step_stream = None
    policy_call_stream = None
    gripper_event_stream = None
    latency_stream = None
    latency_stats: dict[str, list[float]] = {}
    if record_dir is not None:
        frame_dir = record_dir / "frames"
        frame_dir.mkdir(parents=True, exist_ok=True)
        observation_stream = (record_dir / "observations.jsonl").open("a", encoding="utf-8")
        chunk_stream = (record_dir / "chunks.jsonl").open("a", encoding="utf-8")
        step_stream = (record_dir / "steps.jsonl").open("a", encoding="utf-8")
        policy_call_stream = (record_dir / "policy_calls.jsonl").open("a", encoding="utf-8")
        gripper_event_stream = (record_dir / "gripper_events.jsonl").open("a", encoding="utf-8")
        latency_stream = (record_dir / "latency.jsonl").open("a", encoding="utf-8")
        write_record_manifest(record_dir, args, config)
    print("\nVLA 任务开始。按 q 停止。")
    print(f"log: {args.log_jsonl}")
    if record_dir is not None:
        print(f"record: {record_dir}", flush=True)
    period = 1.0 / args.control_hz
    completion_reason = "not_started"
    completion_detail = ""
    executed_steps = 0
    last_step = -1
    last_sent_step = -1
    try:
        with CameraStream(
            args.camera,
            args.width,
            args.height,
            args.warmup,
            warmup_seconds=args.camera_warmup_seconds,
            mock=args.mock_camera,
        ) as camera, args.log_jsonl.open("a", encoding="utf-8") as log_stream, CommandExecutor(executor_cmd, execute=not args.dry_run) as executor:
            key_thread.start()
            if not args.dry_run and not args.mock_proprio:
                wait_for_state(args, timeout=5.0)
            completion_reason = "max_steps"
            current_chunk_id = -1
            current_chunk_step = 0
            current_camera_frame = None
            current_policy_frame = None
            current_model_input = None
            current_model_output = None
            current_processed_chunk = None
            last_gripper_command = None
            for step in range(args.max_steps):
                last_step = step
                if stop_event.is_set():
                    completion_reason = "user_stop"
                    break
                loop_start = time.monotonic()
                proprio = None
                chunk_summary = None
                step_camera_frame = current_camera_frame
                step_policy_frame = current_policy_frame
                need_replan = planner.needs_replan()
                latency = {
                    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                    "step": step,
                    "chunk_id": current_chunk_id,
                    "chunk_action_index": current_chunk_step,
                    "is_replan": need_replan,
                    "camera_read_dt": 0.0,
                    "policy_image_dt": 0.0,
                    "proprio_dt": 0.0,
                    "policy_dt": 0.0,
                    "postprocess_dt": 0.0,
                    "record_io_dt": 0.0,
                    "planner_next_dt": 0.0,
                    "execute_send_dt": 0.0,
                    "sleep_dt": 0.0,
                    "loop_before_sleep_dt": 0.0,
                    "loop_total_dt": 0.0,
                    "period_overrun_dt": 0.0,
                }
                if need_replan:
                    current_chunk_id += 1
                    current_chunk_step = 0
                    latency["chunk_id"] = current_chunk_id
                    latency["chunk_action_index"] = current_chunk_step
                    print(f"{step:04d} 读取相机/状态，准备请求策略...", flush=True)
                    observe_start = time.monotonic()
                    camera_start = time.monotonic()
                    image = camera.read_rgb()
                    latency["camera_read_dt"] = time.monotonic() - camera_start
                    policy_image_start = time.monotonic()
                    policy_image = prepare_policy_image_rgb(image)
                    latency["policy_image_dt"] = time.monotonic() - policy_image_start
                    proprio_start = time.monotonic()
                    proprio = np.zeros(15, dtype=np.float32) if args.mock_proprio else read_proprio(args)
                    latency["proprio_dt"] = time.monotonic() - proprio_start
                    policy_image_shape = tuple(policy_image.shape) if not args.mock_policy else tuple(image.shape)
                    if frame_dir is not None and observation_stream is not None:
                        record_start = time.monotonic()
                        original_name = f"step_{step:04d}_camera.jpg"
                        policy_name = f"step_{step:04d}_policy.jpg"
                        current_camera_frame = f"frames/{original_name}"
                        current_policy_frame = f"frames/{policy_name}"
                        save_rgb_jpeg(frame_dir / original_name, image)
                        save_rgb_jpeg(frame_dir / policy_name, policy_image, quality=95)
                        obs_row = {
                            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                            "step": step,
                            "chunk_id": current_chunk_id,
                            "camera_frame": current_camera_frame,
                            "policy_frame": current_policy_frame,
                            "image_shape": list(image.shape),
                            "policy_image_shape": list(policy_image.shape),
                            "proprio": proprio.astype(float).tolist(),
                            "ee_xyz": proprio[7:10].astype(float).tolist(),
                            "gripper_width": float(proprio[14]),
                        }
                        write_jsonl_row(observation_stream, obs_row)
                        latency["record_io_dt"] += time.monotonic() - record_start
                    print(
                        f"{step:04d} observation ready: image={tuple(image.shape)} "
                        f"policy_image={policy_image_shape} "
                        f"proprio[0:3]={np.round(proprio[:3], 4).tolist()} "
                        f"dt={time.monotonic() - observe_start:.3f}s",
                        flush=True,
                    )
                    infer_start = time.monotonic()
                    try:
                        raw_chunk = policy.infer(image, proprio)
                    except Exception as exc:
                        completion_reason = "policy_error"
                        completion_detail = f"{type(exc).__name__}: {exc}"
                        print(
                            f"{step:04d} 策略请求失败，发送停止命令并结束 VLA: "
                            f"{completion_detail}",
                            flush=True,
                        )
                        stop = np.zeros(7, dtype=np.float32)
                        for _ in range(3):
                            try:
                                executor.send_velocity(stop)
                            except Exception:
                                break
                            time.sleep(0.05)
                        break
                    infer_dt = time.monotonic() - infer_start
                    latency["policy_dt"] = infer_dt
                    postprocess_start = time.monotonic()
                    processed_chunk = post.process_chunk(raw_chunk)
                    planner.add_chunk(processed_chunk)
                    chunk_summary = summarize_chunk(raw_chunk, processed_chunk)
                    latency["postprocess_dt"] = time.monotonic() - postprocess_start
                    current_processed_chunk = processed_chunk
                    input_payload = {
                        "image_source": f"/dev/video{args.camera}",
                        "camera_frame": current_camera_frame,
                        "policy_frame": current_policy_frame,
                        "image_shape": list(image.shape),
                        "policy_image_shape": list(policy_image.shape),
                        "image_payload_format": "jpeg_base64",
                        "image_payload_jpeg_quality": 95,
                        "prompt": args.prompt,
                        "instruction": args.prompt,
                        "unnorm_key": args.unnorm_key,
                        "center_crop": True,
                        "proprio": proprio.astype(float).tolist(),
                        "state": proprio.astype(float).tolist(),
                        "ee_xyz": proprio[7:10].astype(float).tolist(),
                        "gripper_width": float(proprio[14]),
                    }
                    output_payload = {
                        "raw_chunk": np.asarray(raw_chunk, dtype=np.float32).astype(float).tolist(),
                        "processed_chunk": processed_chunk.astype(float).tolist(),
                        "chunk_summary": chunk_summary,
                    }
                    current_model_input = input_payload
                    current_model_output = output_payload
                    if chunk_stream is not None:
                        record_start = time.monotonic()
                        chunk_row = {
                            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                            "chunk_id": current_chunk_id,
                            "start_step": step,
                            "camera_frame": current_camera_frame,
                            "policy_frame": current_policy_frame,
                            "proprio": proprio.astype(float).tolist(),
                            "ee_xyz": proprio[7:10].astype(float).tolist(),
                            "gripper_width": float(proprio[14]),
                            "raw_chunk": np.asarray(raw_chunk, dtype=np.float32).astype(float).tolist(),
                            "processed_chunk": processed_chunk.astype(float).tolist(),
                            "chunk_summary": chunk_summary,
                            "control_hz": args.control_hz,
                            "replan_steps": args.replan_steps,
                            "model_input": input_payload,
                            "model_output": output_payload,
                            "policy_dt": infer_dt,
                        }
                        write_jsonl_row(chunk_stream, chunk_row)
                        latency["record_io_dt"] += time.monotonic() - record_start
                    if policy_call_stream is not None:
                        record_start = time.monotonic()
                        policy_call_row = {
                            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                            "step": step,
                            "chunk_id": current_chunk_id,
                            "request": input_payload,
                            "response": output_payload,
                            "policy_dt": infer_dt,
                            "safety": asdict(config),
                            "temporal_mode": args.temporal_mode,
                            "ensemble_decay": args.ensemble_decay,
                            "action_scale": args.action_scale,
                            "gripper_control": "direct_sign_command_no_latch",
                        }
                        write_jsonl_row(policy_call_stream, policy_call_row)
                        latency["record_io_dt"] += time.monotonic() - record_start
                    raw_first = np.asarray(raw_chunk, dtype=np.float32)[0]
                    proc_first = processed_chunk[0]
                    print(
                        f"{step:04d} policy dt={infer_dt:.3f}s "
                        f"raw0={format_action(raw_first)} processed0={format_action(proc_first)}",
                        flush=True,
                    )
                    step_camera_frame = current_camera_frame
                    step_policy_frame = current_policy_frame
                elif record_dir is not None and args.record_every_step:
                    camera_start = time.monotonic()
                    image = camera.read_rgb()
                    latency["camera_read_dt"] = time.monotonic() - camera_start
                    policy_image_start = time.monotonic()
                    policy_image = prepare_policy_image_rgb(image)
                    latency["policy_image_dt"] = time.monotonic() - policy_image_start
                    proprio_start = time.monotonic()
                    proprio = np.zeros(15, dtype=np.float32) if args.mock_proprio else read_proprio(args)
                    latency["proprio_dt"] = time.monotonic() - proprio_start
                    record_start = time.monotonic()
                    original_name = f"step_{step:04d}_camera.jpg"
                    policy_name = f"step_{step:04d}_policy.jpg"
                    step_camera_frame = f"frames/{original_name}"
                    step_policy_frame = f"frames/{policy_name}"
                    save_rgb_jpeg(frame_dir / original_name, image)
                    save_rgb_jpeg(frame_dir / policy_name, policy_image, quality=95)
                    current_camera_frame = step_camera_frame
                    current_policy_frame = step_policy_frame
                    if observation_stream is not None:
                        obs_row = {
                            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                            "step": step,
                            "chunk_id": current_chunk_id,
                            "camera_frame": step_camera_frame,
                            "policy_frame": step_policy_frame,
                            "image_shape": list(image.shape),
                            "policy_image_shape": list(policy_image.shape),
                            "proprio": proprio.astype(float).tolist(),
                            "ee_xyz": proprio[7:10].astype(float).tolist(),
                            "gripper_width": float(proprio[14]),
                            "record_only": True,
                        }
                        write_jsonl_row(observation_stream, obs_row)
                    latency["record_io_dt"] += time.monotonic() - record_start
                elif record_dir is not None:
                    proprio_start = time.monotonic()
                    proprio = np.zeros(15, dtype=np.float32) if args.mock_proprio else read_proprio(args)
                    latency["proprio_dt"] = time.monotonic() - proprio_start

                planner_start = time.monotonic()
                planned_action = planner.next_action()
                latency["planner_next_dt"] = time.monotonic() - planner_start
                action = planned_action.copy()
                action[:3] *= float(args.action_scale)
                velocity_action = post.action_to_velocity(action)
                try:
                    execute_start = time.monotonic()
                    executor.send_velocity(velocity_action)
                    latency["execute_send_dt"] = time.monotonic() - execute_start
                    last_sent_step = step
                except Exception as exc:
                    completion_reason = "executor_error"
                    completion_detail = f"{type(exc).__name__}: {exc}"
                    print(f"{step:04d} 控制执行器断开，停止 VLA: {completion_detail}", flush=True)
                    break
                if np.allclose(velocity_action[:6], 0.0, atol=1e-9) and float(velocity_action[6]) == 0.0:
                    motion_note = "注意: 本步动作被处理为全 0，机械臂不会移动"
                else:
                    motion_note = (
                        f"cmd_vel_xyz_cm_s={np.round(velocity_action[:3] * 100.0, 2).tolist()} "
                        f"cmd_w_rad_s={np.round(velocity_action[3:6], 3).tolist()}"
                    )
                row = {
                    "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                    "step": step,
                    "chunk_id": current_chunk_id,
                    "chunk_action_index": current_chunk_step,
                    "camera_frame": step_camera_frame,
                    "policy_frame": step_policy_frame,
                    "planned_action_delta": planned_action.astype(float).tolist(),
                    "action_delta": action.astype(float).tolist(),
                    "action_scale": float(args.action_scale),
                    "velocity_command": velocity_action.astype(float).tolist(),
                    "gripper_command": gripper_label(float(action[6])),
                    "planned_gripper_command": gripper_label(float(planned_action[6])),
                    "gripper_control": "direct_sign_command_no_latch",
                    "chunk_summary": chunk_summary,
                    "proprio": None if proprio is None else proprio.astype(float).tolist(),
                    "safety": asdict(config),
                    "latency": latency,
                }
                write_jsonl_row(log_stream, row)
                if step_stream is not None:
                    write_jsonl_row(step_stream, row)
                current_gripper_command = row["gripper_command"]
                transition = (
                    last_gripper_command is not None
                    and current_gripper_command != last_gripper_command
                )
                if gripper_event_stream is not None and (
                    current_gripper_command == "close" or transition
                ):
                    event_row = {
                        "timestamp_utc": row["timestamp_utc"],
                        "event": "close_command" if current_gripper_command == "close" else "gripper_transition",
                        "step": step,
                        "chunk_id": current_chunk_id,
                        "chunk_action_index": current_chunk_step,
                        "previous_gripper_command": last_gripper_command,
                        "gripper_command": current_gripper_command,
                        "planned_gripper_command": row["planned_gripper_command"],
                        "planned_action_delta": planned_action.astype(float).tolist(),
                        "action_delta": action.astype(float).tolist(),
                        "velocity_command": velocity_action.astype(float).tolist(),
                        "action_scale": float(args.action_scale),
                        "camera_frame": step_camera_frame,
                        "policy_frame": step_policy_frame,
                        "proprio": None if proprio is None else proprio.astype(float).tolist(),
                        "ee_xyz": None if proprio is None else proprio[7:10].astype(float).tolist(),
                        "gripper_width": None if proprio is None else float(proprio[14]),
                        "model_input": current_model_input,
                        "model_output": current_model_output,
                        "safety": asdict(config),
                        "note": "Recorded because gripper command is close or changed state.",
                    }
                    write_jsonl_row(gripper_event_stream, event_row)
                last_gripper_command = current_gripper_command
                executed_steps += 1
                current_chunk_step += 1
                print(
                    f"{step:04d} dx={action[0]:+.4f} dy={action[1]:+.4f} dz={action[2]:+.4f} "
                    f"rx={action[3]:+.4f} ry={action[4]:+.4f} rz={action[5]:+.4f} "
                    f"gripper={gripper_label(float(action[6]))}"
                    f" (scale={float(args.action_scale):g}, planned_xyz={np.round(planned_action[:3], 4).tolist()})"
                    f" | {motion_note}",
                    flush=True,
                )
                elapsed = time.monotonic() - loop_start
                latency["loop_before_sleep_dt"] = elapsed
                if elapsed < period:
                    latency["sleep_dt"] = period - elapsed
                    time.sleep(latency["sleep_dt"])
                latency["loop_total_dt"] = time.monotonic() - loop_start
                latency["period_overrun_dt"] = max(0.0, latency["loop_before_sleep_dt"] - period)
                update_latency_stats(latency_stats, latency)
                if latency_stream is not None:
                    write_jsonl_row(latency_stream, latency)
            stop = np.zeros(7, dtype=np.float32)
            for _ in range(3):
                try:
                    executor.send_velocity(stop)
                except Exception:
                    if completion_reason == "max_steps":
                        completion_reason = "executor_error_during_stop"
                        completion_detail = "executor disconnected while sending final stop"
                    break
                time.sleep(0.05)
    finally:
        if record_dir is not None:
            write_record_end_status(
                record_dir,
                reason=completion_reason,
                detail=completion_detail,
                executed_steps=executed_steps,
                last_step=last_step,
                last_sent_step=last_sent_step,
                latency_summary=summarize_latency_stats(latency_stats),
            )
        if observation_stream is not None:
            observation_stream.close()
        if chunk_stream is not None:
            chunk_stream.close()
        if step_stream is not None:
            step_stream.close()
        if policy_call_stream is not None:
            policy_call_stream.close()
        if gripper_event_stream is not None:
            gripper_event_stream.close()
        if latency_stream is not None:
            latency_stream.close()
    stop_event.set()
    print(f"VLA 任务已停止，原因: {completion_reason}")
    return completion_reason


def create_record_dir(args: argparse.Namespace) -> Path | None:
    if args.record_root is None:
        return None
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    name = f"{stamp}_{args.remote_checkpoint}"
    record_dir = args.record_root / name
    index = 1
    while record_dir.exists():
        index += 1
        record_dir = args.record_root / f"{name}_{index}"
    record_dir.mkdir(parents=True, exist_ok=False)
    return record_dir


def write_record_manifest(record_dir: Path, args: argparse.Namespace, config: SafetyConfig) -> None:
    manifest = {
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "prompt": args.prompt,
        "robot_host": args.robot_host,
        "camera": args.camera,
        "remote_checkpoint": args.remote_checkpoint,
        "remote_host": args.remote_host,
        "remote_port": args.remote_port,
        "control": {
            "temporal_mode": args.temporal_mode,
            "control_hz": args.control_hz,
            "replan_steps": args.replan_steps,
            "max_steps": args.max_steps,
            "max_delta_trans": args.max_delta_trans,
            "max_velocity_trans": args.max_velocity_trans,
            "action_scale": args.action_scale,
            "executor_max_runtime": args.executor_max_runtime,
            "record_every_step": args.record_every_step,
        },
        "camera_runtime": {
            "width": args.width,
            "height": args.height,
            "warmup_frames": args.warmup,
            "warmup_seconds": args.camera_warmup_seconds,
            "policy_resize": [224, 224],
            "policy_center_crop": True,
            "policy_payload_format": "jpeg_base64",
            "policy_payload_jpeg_quality": 95,
        },
        "gripper_control": "direct_sign_command_no_latch",
        "safety": asdict(config),
        "files": {
            "observations": "observations.jsonl",
            "chunks": "chunks.jsonl",
            "policy_calls": "policy_calls.jsonl",
            "gripper_events": "gripper_events.jsonl",
            "latency": "latency.jsonl",
            "steps": "steps.jsonl",
            "end_status": "end_status.json",
            "frames": "frames/",
        },
    }
    (record_dir / "manifest.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def write_record_end_status(
    record_dir: Path,
    *,
    reason: str,
    detail: str,
    executed_steps: int,
    last_step: int,
    last_sent_step: int,
    latency_summary: dict[str, Any] | None = None,
) -> None:
    status = {
        "ended_utc": datetime.now(timezone.utc).isoformat(),
        "reason": reason,
        "detail": detail,
        "executed_steps": executed_steps,
        "last_step": last_step,
        "last_sent_step": last_sent_step,
        "latency_summary": latency_summary or {},
    }
    (record_dir / "end_status.json").write_text(
        json.dumps(status, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )


def write_jsonl_row(stream, row: dict[str, Any]) -> None:
    stream.write(json.dumps(row, separators=(",", ":"), ensure_ascii=False) + "\n")
    stream.flush()
    try:
        os.fsync(stream.fileno())
    except OSError:
        pass


def save_rgb_jpeg(path: Path, image_rgb: np.ndarray, *, quality: int = 92) -> None:
    bgr = cv2.cvtColor(np.asarray(image_rgb, dtype=np.uint8), cv2.COLOR_RGB2BGR)
    ok = cv2.imwrite(str(path), bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError(f"failed to write image: {path}")


def wait_for_state(args: argparse.Namespace, timeout: float) -> None:
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        try:
            _ = read_proprio(args)
            return
        except Exception as exc:
            last_error = exc
            time.sleep(0.1)
    raise RuntimeError(f"waiting for fresh state JSONL failed: {last_error}")


def wait_for_http_health(url: str, timeout: float) -> None:
    import requests

    print(f"等待策略服务器就绪: {url}")
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        try:
            response = requests.get(url, timeout=2.0)
            if response.ok and response.json().get("ok"):
                print("策略服务器已就绪:", response.json())
                return
        except Exception as exc:
            last_error = exc
        time.sleep(2.0)
    raise RuntimeError(f"policy server did not become healthy within {timeout:.0f}s: {last_error}")


def health_url_for_server_url(server_url: str) -> str:
    parts = urlsplit(server_url)
    path = parts.path.rstrip("/")
    if path.endswith("/act"):
        path = path[: -len("/act")]
    path = f"{path}/health" if path else "/health"
    return urlunsplit((parts.scheme, parts.netloc, path, "", ""))


def format_action(action: np.ndarray) -> str:
    values = np.asarray(action, dtype=np.float32)
    return (
        "["
        f"dx={values[0]:+.4f},dy={values[1]:+.4f},dz={values[2]:+.4f},"
        f"rx={values[3]:+.4f},ry={values[4]:+.4f},rz={values[5]:+.4f},g={values[6]:+.3f}"
        "]"
    )


def update_latency_stats(stats: dict[str, list[float]], row: dict[str, Any]) -> None:
    for key, value in row.items():
        if not key.endswith("_dt"):
            continue
        try:
            stats.setdefault(key, []).append(float(value))
        except (TypeError, ValueError):
            continue


def summarize_latency_stats(stats: dict[str, list[float]]) -> dict[str, dict[str, float]]:
    summary: dict[str, dict[str, float]] = {}
    for key, values in stats.items():
        if not values:
            continue
        array = np.asarray(values, dtype=np.float64)
        summary[key] = {
            "count": int(array.size),
            "mean": float(np.mean(array)),
            "p50": float(np.percentile(array, 50)),
            "p95": float(np.percentile(array, 95)),
            "max": float(np.max(array)),
        }
    return summary


def effective_unnorm_key(args: argparse.Namespace) -> str:
    requested = getattr(args, "unnorm_key", "auto")
    if requested and requested != "auto":
        return requested
    checkpoint = getattr(args, "remote_checkpoint", "easy50000")
    if checkpoint == "hard80000" or "hard" in checkpoint:
        return HARD_UNNORM_KEY
    return EASY_UNNORM_KEY


def shell_quote(value: str) -> str:
    return "'" + value.replace("'", "'\"'\"'") + "'"


if __name__ == "__main__":
    main()
