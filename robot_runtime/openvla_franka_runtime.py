#!/usr/bin/env python3
"""OpenVLA-OFT robot-side runtime for Franka Research 3.

The default mode is a dry run: it queries or mocks a policy, post-processes the
7D Franka action chunk, logs what would be executed, and never moves the robot.
Use --execute together with --executor-cmd only after validating the dry-run log.
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import math
import subprocess
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import cv2
import numpy as np


DEFAULT_PROMPT = "pick up the banana and place it into the plate"
DEFAULT_UNNORM_KEY = "franka3_banana_plate_all_success"
DEFAULT_STATE_JSONL = Path("datasets/live/franka_fci_state.jsonl")


@dataclass(frozen=True)
class SafetyConfig:
    control_hz: float = 10.0
    replan_steps: int = 4
    action_dim: int = 7
    expected_chunk: int = 16
    trans_deadband: float = 0.0005
    rot_deadband: float = 0.002
    gripper_deadband: float = 0.2
    max_delta_trans: float = 0.012
    max_delta_rot: float = 0.06
    max_velocity_trans: float = 0.12
    max_velocity_rot: float = 0.45
    open_threshold: float = 0.2
    close_threshold: float = -0.2


class OpenVlaPolicyClient:
    def __init__(
        self,
        server_url: str,
        *,
        timeout: float,
        prompt: str,
        unnorm_key: str,
        center_crop: bool,
        image_size: int = 224,
        request_retries: int = 2,
        retry_delay: float = 0.5,
    ) -> None:
        self.server_url = server_url.rstrip("/")
        self.timeout = timeout
        self.prompt = prompt
        self.unnorm_key = unnorm_key
        self.center_crop = center_crop
        self.image_size = image_size
        self.request_retries = max(1, int(request_retries))
        self.retry_delay = max(0.0, float(retry_delay))
        self._session = None

    def session(self):
        import requests

        if self._session is None:
            self._session = requests.Session()
            adapter = requests.adapters.HTTPAdapter(pool_connections=1, pool_maxsize=1, max_retries=0)
            self._session.mount("http://", adapter)
            self._session.mount("https://", adapter)
        return self._session

    def infer(self, image_rgb: np.ndarray, proprio: np.ndarray) -> np.ndarray:
        policy_image = prepare_policy_image_rgb(image_rgb, size=self.image_size)
        payload = {
            "image": encode_rgb_jpeg_base64(policy_image),
            "state": np.asarray(proprio, dtype=np.float32).astype(float).tolist(),
            "proprio": np.asarray(proprio, dtype=np.float32).astype(float).tolist(),
            "instruction": self.prompt,
            "prompt": self.prompt,
            "unnorm_key": self.unnorm_key,
            "center_crop": self.center_crop,
        }
        last_error: Exception | None = None
        for attempt in range(1, self.request_retries + 1):
            try:
                response = self.session().post(self.server_url, json=payload, timeout=self.timeout)
                response.raise_for_status()
                return extract_action_chunk(response.json())
            except Exception as exc:
                last_error = exc
                if self._session is not None:
                    self._session.close()
                    self._session = None
                if attempt >= self.request_retries:
                    break
                time.sleep(self.retry_delay)
        assert last_error is not None
        raise last_error


class MockPolicyClient:
    def __init__(self, chunk: int = 16) -> None:
        self.chunk = chunk
        self.step = 0

    def infer(self, image_rgb: np.ndarray, proprio: np.ndarray) -> np.ndarray:
        del image_rgb, proprio
        actions = np.zeros((self.chunk, 7), dtype=np.float32)
        for i in range(self.chunk):
            phase = self.step + i
            actions[i, 0] = 0.002 * math.sin(phase / 5.0)
            actions[i, 1] = -0.0015
            actions[i, 2] = 0.0008 if phase < 8 else 0.0
            actions[i, 5] = 0.005 * math.sin(phase / 8.0)
            actions[i, 6] = -0.8 if phase > 10 else 0.0
        self.step += 1
        return actions


class ActionPostProcessor:
    def __init__(self, config: SafetyConfig) -> None:
        self.config = config

    def validate_chunk(self, actions: Any) -> np.ndarray:
        array = np.asarray(actions, dtype=np.float32)
        if array.ndim == 1:
            array = array.reshape(1, -1)
        if array.ndim != 2 or array.shape[1] != self.config.action_dim:
            raise ValueError(f"expected action chunk shape (H,7), got {array.shape}")
        if not np.all(np.isfinite(array)):
            raise ValueError("action chunk contains NaN or Inf")
        if array.shape[0] < 1:
            raise ValueError("empty action chunk")
        return array

    def process_chunk(self, actions: Any) -> np.ndarray:
        array = self.validate_chunk(actions).copy()
        array[:, :3] = apply_deadband(array[:, :3], self.config.trans_deadband)
        array[:, 3:6] = apply_deadband(array[:, 3:6], self.config.rot_deadband)
        array[:, :3] = np.clip(array[:, :3], -self.config.max_delta_trans, self.config.max_delta_trans)
        array[:, 3:6] = np.clip(array[:, 3:6], -self.config.max_delta_rot, self.config.max_delta_rot)
        array[:, 6] = np.asarray(
            [self.discretize_gripper(float(value)) for value in array[:, 6]],
            dtype=np.float32,
        )
        return array

    def discretize_gripper(self, value: float) -> float:
        if abs(value) <= self.config.gripper_deadband:
            return 0.0
        if value > self.config.open_threshold:
            return 1.0
        if value < self.config.close_threshold:
            return -1.0
        return 0.0

    def action_to_velocity(self, action: np.ndarray) -> np.ndarray:
        velocity = np.asarray(action, dtype=np.float32).copy()
        velocity[:6] *= self.config.control_hz
        velocity[:3] = np.clip(velocity[:3], -self.config.max_velocity_trans, self.config.max_velocity_trans)
        velocity[3:6] = np.clip(velocity[3:6], -self.config.max_velocity_rot, self.config.max_velocity_rot)
        return velocity


class ActionChunkPlanner:
    """Choose executable actions from repeated OpenVLA action chunks."""

    def __init__(self, mode: str, *, replan_steps: int, ensemble_decay: float) -> None:
        if mode not in {"latest", "open_loop", "temporal_ensemble"}:
            raise ValueError(f"unknown temporal mode: {mode}")
        self.mode = mode
        self.replan_steps = max(1, replan_steps)
        self.ensemble_decay = float(ensemble_decay)
        self.history: list[tuple[int, np.ndarray]] = []
        self.global_step = 0
        self.open_loop_buffer: list[np.ndarray] = []

    def add_chunk(self, chunk: np.ndarray) -> None:
        chunk = np.asarray(chunk, dtype=np.float32)
        if self.mode == "open_loop":
            self.open_loop_buffer = [row.copy() for row in chunk[: self.replan_steps]]
        else:
            self.history.append((self.global_step, chunk.copy()))
            max_history = max(32, chunk.shape[0] * 2)
            self.history = self.history[-max_history:]

    def next_action(self) -> np.ndarray:
        if self.mode == "open_loop":
            if not self.open_loop_buffer:
                raise RuntimeError("open-loop buffer is empty; add a chunk first")
            action = self.open_loop_buffer.pop(0)
        elif self.mode == "latest":
            if not self.history:
                raise RuntimeError("no action chunk available")
            start_step, chunk = self.history[-1]
            index = min(max(0, self.global_step - start_step), chunk.shape[0] - 1)
            action = chunk[index].copy()
        else:
            action = self._temporal_ensemble_action()
        self.global_step += 1
        return action

    def needs_replan(self) -> bool:
        if self.mode == "open_loop":
            return not self.open_loop_buffer
        if not self.history:
            return True
        start_step, chunk = self.history[-1]
        return self.global_step - start_step >= self.replan_steps

    def _temporal_ensemble_action(self) -> np.ndarray:
        weighted: list[tuple[float, np.ndarray]] = []
        history_len = len(self.history)
        for history_index, (start_step, chunk) in enumerate(self.history):
            index = self.global_step - start_step
            if 0 <= index < chunk.shape[0]:
                age = history_len - 1 - history_index
                weight = self.ensemble_decay ** age
                weighted.append((weight, chunk[index]))
        if not weighted:
            raise RuntimeError("no valid temporal-ensemble action at current step")
        total = sum(weight for weight, _ in weighted)
        action = sum(weight * row for weight, row in weighted) / total
        action = np.asarray(action, dtype=np.float32)
        # Gripper commands are discrete on the robot; prefer the newest valid chunk.
        action[6] = weighted[-1][1][6]
        return action


class GripperDebounceFilter:
    """Filter isolated gripper open/close predictions before robot execution."""

    def __init__(
        self,
        *,
        open_confirm_steps: int = 8,
        close_confirm_steps: int = 1,
        release_lockout_steps: int = 50,
    ) -> None:
        self.open_confirm_steps = max(1, int(open_confirm_steps))
        self.close_confirm_steps = max(1, int(close_confirm_steps))
        self.release_lockout_steps = max(0, int(release_lockout_steps))
        self.release_lockout_remaining = 0
        self.open_count = 0
        self.close_count = 0
        self.latched_closed = False
        self.last_note = "init"

    def filter(self, command: float) -> float:
        if self.release_lockout_remaining > 0:
            self.release_lockout_remaining -= 1
        if command < 0.0:
            if self.latched_closed:
                self.open_count = 0
                self.close_count = 0
                self.last_note = "close suppressed; already holding"
                return 0.0
            self.close_count += 1
            self.open_count = 0
            if self.close_count >= self.close_confirm_steps:
                self.latched_closed = True
                self.release_lockout_remaining = self.release_lockout_steps
                self.last_note = f"close accepted ({self.close_count}/{self.close_confirm_steps})"
                return -1.0
            self.last_note = f"close debounced ({self.close_count}/{self.close_confirm_steps})"
            return 0.0
        if command > 0.0:
            self.close_count = 0
            if self.latched_closed and self.release_lockout_remaining > 0:
                self.open_count = 0
                self.last_note = (
                    f"open suppressed by release lockout "
                    f"({self.release_lockout_remaining}/{self.release_lockout_steps})"
                )
                return 0.0
            self.open_count += 1
            if self.latched_closed and self.open_count < self.open_confirm_steps:
                self.last_note = f"open suppressed while holding ({self.open_count}/{self.open_confirm_steps})"
                return 0.0
            self.latched_closed = False
            self.release_lockout_remaining = 0
            self.last_note = f"open accepted ({self.open_count}/{self.open_confirm_steps})"
            return 1.0
        self.open_count = 0
        self.close_count = 0
        if self.latched_closed and self.release_lockout_remaining > 0:
            self.last_note = f"hold locked ({self.release_lockout_remaining}/{self.release_lockout_steps})"
        else:
            self.last_note = "hold"
        return 0.0

    def state(self) -> dict[str, Any]:
        return {
            "open_count": self.open_count,
            "close_count": self.close_count,
            "latched_closed": self.latched_closed,
            "release_lockout_remaining": self.release_lockout_remaining,
            "release_lockout_steps": self.release_lockout_steps,
            "note": self.last_note,
            "open_confirm_steps": self.open_confirm_steps,
            "close_confirm_steps": self.close_confirm_steps,
        }


class CommandExecutor:
    def __init__(self, command: str | None, *, execute: bool) -> None:
        self.command = command
        self.execute = execute
        self.process: subprocess.Popen[str] | None = None
        if self.execute and not self.command:
            raise ValueError("--execute requires --executor-cmd")

    def __enter__(self) -> "CommandExecutor":
        if self.execute:
            self.process = subprocess.Popen(
                self.command,
                shell=True,
                text=True,
                stdin=subprocess.PIPE,
            )
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if self.process is None:
            return
        if self.process.stdin:
            try:
                self.process.stdin.write("quit\n")
                self.process.stdin.flush()
                self.process.stdin.close()
            except BrokenPipeError:
                pass
        try:
            self.process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self.process.terminate()
            self.process.wait(timeout=5.0)

    def send_velocity(self, velocity_action: np.ndarray) -> None:
        line = " ".join(f"{float(value):.8f}" for value in velocity_action.tolist())
        if not self.execute:
            return
        if self.process is None or self.process.stdin is None:
            raise RuntimeError("executor is not running")
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="OpenVLA-OFT Franka runtime.")
    parser.add_argument("--server-url", default="http://127.0.0.1:8777/act")
    parser.add_argument("--mock-policy", action="store_true")
    parser.add_argument("--camera", type=int, default=4)
    parser.add_argument("--mock-camera", action="store_true")
    parser.add_argument("--image", type=Path, help="Use a fixed RGB image instead of a camera.")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--warmup", type=int, default=5)
    parser.add_argument("--prompt", default=DEFAULT_PROMPT)
    parser.add_argument("--unnorm-key", default=DEFAULT_UNNORM_KEY)
    parser.add_argument("--center-crop", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--state-jsonl", type=Path, default=DEFAULT_STATE_JSONL)
    parser.add_argument("--mock-proprio", action="store_true")
    parser.add_argument("--steps", type=int, default=20)
    parser.add_argument("--control-hz", type=float, default=10.0)
    parser.add_argument("--replan-steps", type=int, default=4)
    parser.add_argument(
        "--temporal-mode",
        choices=["latest", "open_loop", "temporal_ensemble"],
        default="latest",
    )
    parser.add_argument("--ensemble-decay", type=float, default=0.6)
    parser.add_argument("--trans-deadband", type=float, default=0.0005)
    parser.add_argument("--rot-deadband", type=float, default=0.002)
    parser.add_argument("--gripper-deadband", type=float, default=0.2)
    parser.add_argument("--max-delta-trans", type=float, default=0.012)
    parser.add_argument(
        "--action-scale",
        type=float,
        default=1.0,
        help="Scale dx/dy/dz after policy post-processing and before execution.",
    )
    parser.add_argument("--max-delta-rot", type=float, default=0.06)
    parser.add_argument("--max-velocity-trans", type=float, default=0.12)
    parser.add_argument("--max-velocity-rot", type=float, default=0.45)
    parser.add_argument("--open-threshold", type=float, default=0.2)
    parser.add_argument("--close-threshold", type=float, default=-0.2)
    parser.add_argument("--gripper-open-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-close-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-release-lockout-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--policy-timeout", type=float, default=30.0)
    parser.add_argument("--log-jsonl", type=Path, default=Path("dryrun_logs/openvla_franka_runtime.jsonl"))
    parser.add_argument("--execute", action="store_true")
    parser.add_argument(
        "--executor-cmd",
        help=(
            "Command that reads lines 'vx vy vz wx wy wz gripper' from stdin. "
            "Only used with --execute."
        ),
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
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
    planner = ActionChunkPlanner(
        args.temporal_mode,
        replan_steps=config.replan_steps,
        ensemble_decay=args.ensemble_decay,
    )
    policy = (
        MockPolicyClient(chunk=config.expected_chunk)
        if args.mock_policy
        else OpenVlaPolicyClient(
            args.server_url,
            timeout=args.policy_timeout,
            prompt=args.prompt,
            unnorm_key=args.unnorm_key,
            center_crop=args.center_crop,
        )
    )

    args.log_jsonl.parent.mkdir(parents=True, exist_ok=True)
    print("OpenVLA Franka runtime")
    print(f"mode: {'EXECUTE' if args.execute else 'DRY-RUN'}")
    print(f"prompt: {args.prompt}")
    print(f"temporal_mode: {args.temporal_mode}, replan_steps: {args.replan_steps}, control_hz: {args.control_hz:g}")
    print(f"log: {args.log_jsonl}")

    period = 1.0 / config.control_hz
    with args.log_jsonl.open("a", encoding="utf-8") as log_stream, CommandExecutor(
        args.executor_cmd, execute=args.execute
    ) as executor:
        for step in range(args.steps):
            loop_start = time.monotonic()
            if planner.needs_replan():
                image = read_rgb_frame(args)
                proprio = read_proprio(args)
                raw_chunk = policy.infer(image, proprio)
                processed_chunk = post.process_chunk(raw_chunk)
                planner.add_chunk(processed_chunk)
                chunk_summary = summarize_chunk(raw_chunk, processed_chunk)
            else:
                image = None
                proprio = None
                chunk_summary = None

            planned_action = planner.next_action()
            action = planned_action.copy()
            action[:3] *= args.action_scale
            velocity_action = post.action_to_velocity(action)
            executor.send_velocity(velocity_action)
            log_row = {
                "timestamp_utc": datetime.now(timezone.utc).isoformat(),
                "step": step,
                "execute": bool(args.execute),
                "temporal_mode": args.temporal_mode,
                "planned_action_delta": planned_action.astype(float).tolist(),
                "action_delta": action.astype(float).tolist(),
                "action_scale": args.action_scale,
                "velocity_command": velocity_action.astype(float).tolist(),
                "gripper_command": gripper_label(float(action[6])),
                "planned_gripper_command": gripper_label(float(planned_action[6])),
                "gripper_control": "direct_sign_command_no_latch",
                "chunk_summary": chunk_summary,
                "proprio": None if proprio is None else proprio.astype(float).tolist(),
                "safety": asdict(config),
            }
            log_stream.write(json.dumps(log_row, separators=(",", ":")) + "\n")
            log_stream.flush()
            print(
                f"step {step:04d}: delta={np.round(action[:6], 5).tolist()} "
                f"gripper={gripper_label(float(action[6]))} "
                f"(scale={args.action_scale:g}, direct gripper)"
            )
            elapsed = time.monotonic() - loop_start
            if elapsed < period:
                time.sleep(period - elapsed)


def read_rgb_frame(args: argparse.Namespace) -> np.ndarray:
    if args.mock_camera:
        image = np.zeros((224, 224, 3), dtype=np.uint8)
        image[:, :, 1] = 80
        image[70:160, 90:150, :] = [230, 210, 40]
        return image
    if args.image:
        bgr = cv2.imread(str(args.image), cv2.IMREAD_COLOR)
        if bgr is None:
            raise RuntimeError(f"failed to read image: {args.image}")
        return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    cap = cv2.VideoCapture(args.camera, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise RuntimeError(f"failed to open /dev/video{args.camera}")
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    ok = False
    frame = None
    for _ in range(max(1, args.warmup)):
        ok, frame = cap.read()
    cap.release()
    if not ok or frame is None:
        raise RuntimeError(f"failed to read frame from /dev/video{args.camera}")
    return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)


def read_proprio(args: argparse.Namespace) -> np.ndarray:
    if args.mock_proprio:
        return np.zeros(15, dtype=np.float32)
    row = read_last_jsonl_row(args.state_jsonl)
    proprio = row.get("proprio")
    if proprio is None:
        q = row.get("q", [])
        transform = row.get("O_T_EE", [])
        width = float(row.get("gripper_width", 0.0))
        pose = pose_from_transform(transform)
        if len(q) == 7 and pose:
            proprio = list(q) + pose[:7] + [width]
    array = np.asarray(proprio, dtype=np.float32)
    if array.shape != (15,):
        raise RuntimeError(f"expected 15D proprio from {args.state_jsonl}, got shape {array.shape}")
    if not np.all(np.isfinite(array)):
        raise RuntimeError("proprio contains NaN or Inf")
    return array


def read_last_jsonl_row(path: Path) -> dict[str, Any]:
    if not path.exists():
        raise FileNotFoundError(f"state jsonl not found: {path}; use --mock-proprio for dry-run")
    valid = None
    with path.open("r", encoding="utf-8") as stream:
        for line in stream:
            line = line.strip()
            if not line:
                continue
            try:
                valid = json.loads(line)
            except json.JSONDecodeError:
                # The writer may be appending the newest row while we read.
                # Keep the most recent complete JSON object instead of failing
                # on a partial trailing line.
                continue
    if valid is None:
        raise RuntimeError(f"state jsonl has no complete JSON rows: {path}")
    return valid


def pose_from_transform(values: Any) -> list[float] | None:
    if len(values) != 16:
        return None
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
    if norm <= 0:
        return None
    return [
        float(values[12]),
        float(values[13]),
        float(values[14]),
        float(qx / norm),
        float(qy / norm),
        float(qz / norm),
        float(qw / norm),
    ]


def encode_rgb_jpeg_base64(image_rgb: np.ndarray) -> str:
    bgr = cv2.cvtColor(np.asarray(image_rgb, dtype=np.uint8), cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 95])
    if not ok:
        raise RuntimeError("failed to JPEG-encode camera image")
    return base64.b64encode(encoded.tobytes()).decode("ascii")


def prepare_policy_image_rgb(image_rgb: np.ndarray, size: int = 224) -> np.ndarray:
    """Mirror the OpenVLA-OFT deployment input size before sending over SSH.

    The policy server still receives center_crop=True, so it applies the same
    final 0.9 center crop used by OpenVLA-OFT inference. Keeping the network
    payload at 224x224 avoids slow 720p JSON/base64 requests during real control.
    """
    image = np.asarray(image_rgb, dtype=np.uint8)
    if size <= 0:
        return image
    from PIL import Image as PILImage

    encoded = io.BytesIO()
    PILImage.fromarray(image).save(encoded, format="JPEG", quality=95)
    encoded.seek(0)
    pil_image = PILImage.open(encoded).convert("RGB")
    resampling = getattr(PILImage, "Resampling", PILImage)
    pil_image = pil_image.resize((size, size), resample=resampling.LANCZOS)
    return np.asarray(pil_image, dtype=np.uint8)


def extract_action_chunk(response: Any) -> np.ndarray:
    if isinstance(response, list):
        return np.asarray(response, dtype=np.float32)
    if not isinstance(response, dict):
        raise ValueError(f"policy response must be JSON object or list, got {type(response).__name__}")
    for key in ("actions", "action", "raw_action", "action_chunk"):
        if key in response:
            return np.asarray(response[key], dtype=np.float32)
    if "result" in response:
        return extract_action_chunk(response["result"])
    raise ValueError(f"policy response did not contain actions; keys={sorted(response)}")


def apply_deadband(values: np.ndarray, threshold: float) -> np.ndarray:
    result = np.asarray(values, dtype=np.float32).copy()
    result[np.abs(result) < threshold] = 0.0
    return result


def summarize_chunk(raw: Any, processed: np.ndarray) -> dict[str, Any]:
    raw_array = np.asarray(raw, dtype=np.float32)
    return {
        "raw_shape": list(raw_array.shape),
        "processed_shape": list(processed.shape),
        "raw_min": float(raw_array.min()),
        "raw_max": float(raw_array.max()),
        "processed_min": float(processed.min()),
        "processed_max": float(processed.max()),
        "first_processed_action": processed[0].astype(float).tolist(),
    }


def gripper_label(value: float) -> str:
    if value > 0.0:
        return "open"
    if value < 0.0:
        return "close"
    return "hold"


if __name__ == "__main__":
    main()
