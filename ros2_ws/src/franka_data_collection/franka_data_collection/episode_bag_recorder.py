#!/usr/bin/env python3
import argparse
import json
import os
import select
import signal
import subprocess
import sys
import termios
import time
import tty
from datetime import datetime, timezone
from pathlib import Path

import yaml


DEFAULT_TOPICS = [
    "/camera/image_raw",
    "/camera/camera_info",
    "/joint_states",
    "/teleop/action_json",
    "/franka/ee_pose_json",
    "/franka/proprio_json",
    "/franka/robot_state_json",
    "/franka/gripper_state_json",
]


HELP = """
Episode bag recorder

  z    开始录制一条 episode
  x    停止当前 episode，并标记成功
  c    停止当前 episode，并标记失败
  v    退出 recorder
"""


REQUIRED_TOPIC_WARNINGS = {
    "/camera/image_raw": "相机图像",
    "/joint_states": "关节状态",
    "/teleop/action_json": "动作 JSON",
    "/franka/ee_pose_json": "末端位姿 JSON",
    "/franka/proprio_json": "OpenVLA proprio JSON",
    "/franka/robot_state_json": "Franka 机器人状态",
    "/franka/gripper_state_json": "夹爪状态",
}


class RawTerminal:
    def __enter__(self):
        self._settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, exc_type, exc, tb):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._settings)

    @staticmethod
    def read_key(timeout_sec: float) -> str | None:
        readable, _, _ = select.select([sys.stdin], [], [], timeout_sec)
        if not readable:
            return None
        return sys.stdin.read(1)


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def safe_name(text: str) -> str:
    return "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in text).strip("_")


def invalid_topics(topics: list[str]) -> list[str]:
    invalid = []
    for topic in topics:
        if not topic.startswith("/") or topic.endswith("/") or "//" in topic:
            invalid.append(topic)
    return invalid


def run_text(command: list[str], timeout: float = 3.0) -> str:
    try:
        result = subprocess.run(
            command,
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
            timeout=timeout,
        )
    except (OSError, subprocess.TimeoutExpired):
        return ""
    return result.stdout


def active_topics() -> set[str]:
    return set(line.strip() for line in run_text(["ros2", "topic", "list"]).splitlines() if line.strip())


def directory_size_bytes(path: Path) -> int:
    if not path.exists():
        return 0
    return sum(file.stat().st_size for file in path.rglob("*") if file.is_file())


def human_size(size_bytes: int) -> str:
    value = float(size_bytes)
    for unit in ["B", "KiB", "MiB", "GiB", "TiB"]:
        if value < 1024.0 or unit == "TiB":
            return f"{value:.1f} {unit}" if unit != "B" else f"{int(value)} B"
        value /= 1024.0
    return f"{size_bytes} B"


def read_bag_summary(bag_dir: Path) -> dict:
    metadata_path = bag_dir / "metadata.yaml"
    if not metadata_path.exists():
        return {"bag_dir": str(bag_dir), "metadata_found": False}
    try:
        data = yaml.safe_load(metadata_path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as exc:
        return {"bag_dir": str(bag_dir), "metadata_found": False, "error": str(exc)}

    info = data.get("rosbag2_bagfile_information", {})
    duration_s = float(info.get("duration", {}).get("nanoseconds", 0)) / 1e9
    topics = {}
    for item in info.get("topics_with_message_count", []):
        metadata = item.get("topic_metadata", {})
        name = metadata.get("name", "")
        if name:
            topics[name] = {
                "type": metadata.get("type", ""),
                "count": int(item.get("message_count", 0)),
            }
    return {
        "bag_dir": str(bag_dir),
        "metadata_found": True,
        "duration_s": duration_s,
        "message_count": int(info.get("message_count", 0)),
        "size_bytes": directory_size_bytes(bag_dir),
        "topics": topics,
    }


def print_bag_summary(summary: dict, requested_topics: list[str]) -> None:
    print("\n录制摘要", flush=True)
    if not summary.get("metadata_found"):
        print("  metadata.yaml 未生成，bag 可能没有正常关闭。", flush=True)
        if summary.get("error"):
            print(f"  错误: {summary['error']}", flush=True)
        if summary.get("rosbag_log"):
            print(f"  rosbag 日志: {summary['rosbag_log']}", flush=True)
        return

    duration_s = float(summary.get("duration_s", 0.0))
    size = human_size(int(summary.get("size_bytes", 0)))
    print(f"  时长: {duration_s:.1f} s", flush=True)
    print(f"  大小: {size}", flush=True)
    print(f"  总消息数: {summary.get('message_count', 0)}", flush=True)

    topics = summary.get("topics", {})
    for topic in requested_topics:
        count = int(topics.get(topic, {}).get("count", 0))
        rate = count / duration_s if duration_s > 0.0 else 0.0
        print(f"  {topic}: {count} 条, {rate:.1f} Hz", flush=True)

    missing = [topic for topic in requested_topics if int(topics.get(topic, {}).get("count", 0)) == 0]
    if missing:
        print("  警告: 这些 topic 没有录到消息: " + ", ".join(missing), flush=True)
    if duration_s > 600:
        print("  警告: 录制超过 10 分钟，请确认不是忘记停止。", flush=True)
    camera_count = int(topics.get("/camera/image_raw", {}).get("count", 0))
    if duration_s > 0 and camera_count / duration_s < 8.0:
        print("  警告: 相机平均帧率低于 8 Hz，明显低于 10 Hz 目标。", flush=True)


class EpisodeRecorder:
    def __init__(self, args: argparse.Namespace) -> None:
        self.output_dir = Path(args.output_dir).expanduser().resolve()
        self.task = args.task
        self.topics = args.topics
        self.storage = args.storage
        self.camera_device = args.camera_device
        self.camera_resolution = args.camera_resolution
        self.camera_fps = args.camera_fps
        self.control_rate_hz = args.control_rate_hz
        self.action_rate_hz = args.action_rate_hz
        self.operator = args.operator
        self.notes = args.notes
        self.process: subprocess.Popen | None = None
        self.current: dict | None = None
        self.started_monotonic: float | None = None
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.output_dir / "episodes.jsonl"

    def start(self) -> None:
        if self.process is not None:
            print("已经在录制中，忽略 z。", flush=True)
            return
        invalid = invalid_topics(self.topics)
        if invalid:
            print(
                "topic 名字不合法，未开始录制: " + ", ".join(invalid),
                flush=True,
            )
            print("topic 必须类似 /joint_states，不能以 / 结尾。", flush=True)
            return
        available = active_topics()
        missing = [topic for topic in self.topics if topic not in available]
        if missing:
            print("启动前检查：以下 topic 当前还没出现：", flush=True)
            for topic in missing:
                label = REQUIRED_TOPIC_WARNINGS.get(topic, "topic")
                print(f"  - {topic} ({label})", flush=True)
            print("仍然会开始录制；如果这些 topic 后续不出现，bag 会缺数据。", flush=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        episode_id = f"{timestamp}_{safe_name(self.task)[:40] or 'task'}"
        bag_dir = self.output_dir / episode_id
        log_path = self.output_dir / f"{episode_id}.rosbag.log"
        command = [
            "ros2",
            "bag",
            "record",
            "--storage",
            self.storage,
            "-o",
            str(bag_dir),
            *self.topics,
        ]
        log_stream = log_path.open("w", encoding="utf-8")
        self.process = subprocess.Popen(
            command,
            preexec_fn=os.setsid,
            stdin=subprocess.DEVNULL,
            stdout=log_stream,
            stderr=subprocess.STDOUT,
        )
        log_stream.close()
        self.current = {
            "episode_id": episode_id,
            "task": self.task,
            "bag_dir": str(bag_dir),
            "rosbag_log": str(log_path),
            "topics": self.topics,
            "storage": self.storage,
            "started_at": utc_now(),
            "command": command,
        }
        self.started_monotonic = time.monotonic()
        print(f"已开始录制: {episode_id}", flush=True)
        print(f"bag 目录: {bag_dir}", flush=True)
        print(f"rosbag 日志: {log_path}", flush=True)
        print("提示: 完成后按 x 标记成功，按 c 标记失败。", flush=True)
        time.sleep(0.5)
        return_code = self.process.poll()
        if return_code is not None:
            print(f"ros2 bag record 启动失败，退出码: {return_code}", flush=True)
            print(f"请查看日志: {log_path}", flush=True)
            self.process = None
            self.current = None

    def stop(self, success: bool) -> None:
        if self.process is None or self.current is None:
            print("当前没有正在录制的 episode。", flush=True)
            return
        print(
            f"正在停止录制: {self.current['episode_id']}，success={bool(success)}",
            flush=True,
        )
        process_group = os.getpgid(self.process.pid)
        os.killpg(process_group, signal.SIGINT)
        try:
            self.process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            print("ros2 bag record 未在 10 秒内退出，发送 SIGTERM。", flush=True)
            os.killpg(process_group, signal.SIGTERM)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                print("ros2 bag record 仍未退出，发送 SIGKILL。", flush=True)
                os.killpg(process_group, signal.SIGKILL)
                self.process.wait(timeout=5)
        self.current["stopped_at"] = utc_now()
        self.current["success"] = bool(success)
        if self.started_monotonic is not None:
            self.current["wall_duration_s"] = round(time.monotonic() - self.started_monotonic, 3)
        summary = read_bag_summary(Path(self.current["bag_dir"]))
        summary["rosbag_log"] = self.current.get("rosbag_log")
        self.current["summary"] = summary
        self.write_episode_metadata(success=bool(success), summary=summary)
        with self.manifest_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(self.current, ensure_ascii=False) + "\n")
        print(f"已停止录制: {self.current['episode_id']}，success={success}", flush=True)
        print_bag_summary(summary, self.topics)
        self.process = None
        self.current = None
        self.started_monotonic = None

    def write_episode_metadata(self, success: bool | None, summary: dict | None) -> None:
        if self.current is None:
            return
        bag_dir = Path(self.current["bag_dir"])
        if not bag_dir.exists():
            return
        metadata = {
            "episode_id": self.current["episode_id"],
            "task_name": safe_name(self.task),
            "instruction": self.task,
            "success": success,
            "camera_device": self.camera_device,
            "camera_resolution": self.camera_resolution,
            "camera_fps": self.camera_fps,
            "camera_format": "MJPG",
            "robot": "Franka Research 3",
            "gripper": "Franka Hand",
            "control_rate_hz": self.control_rate_hz,
            "action_rate_hz": self.action_rate_hz,
            "operator": self.operator,
            "notes": self.notes,
            "topics": self.topics,
            "started_at": self.current.get("started_at"),
            "stopped_at": self.current.get("stopped_at"),
            "summary": summary,
        }
        try:
            bag_dir.mkdir(parents=True, exist_ok=True)
            (bag_dir / "metadata.json").write_text(
                json.dumps(metadata, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
        except OSError as exc:
            print(f"metadata.json 写入失败: {exc}", flush=True)

    def close(self) -> None:
        if self.process is not None:
            self.stop(success=False)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", default="datasets/rosbags")
    parser.add_argument("--task", required=True)
    parser.add_argument("--storage", default="sqlite3", choices=["sqlite3", "mcap"])
    parser.add_argument("--topics", nargs="+", default=DEFAULT_TOPICS)
    parser.add_argument("--camera-device", default="/dev/video4")
    parser.add_argument("--camera-resolution", default="1280x720")
    parser.add_argument("--camera-fps", type=float, default=30.0)
    parser.add_argument("--control-rate-hz", type=float, default=100.0)
    parser.add_argument("--action-rate-hz", type=float, default=10.0)
    parser.add_argument("--operator", default="ww")
    parser.add_argument("--notes", default="")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    recorder = EpisodeRecorder(args)
    print(HELP)
    print(f"任务: {args.task}", flush=True)
    print(f"输出目录: {Path(args.output_dir).expanduser().resolve()}", flush=True)
    print("等待按键：z 开始，x 成功结束，c 失败结束，v 退出。", flush=True)
    print("已过滤 ros2 bag record 的冗长日志；停止后会自动打印摘要。", flush=True)
    try:
        with RawTerminal():
            while True:
                key = RawTerminal.read_key(0.1)
                if key == "z":
                    print("收到 z：开始录制。", flush=True)
                    recorder.start()
                elif key == "x":
                    print("收到 x：按成功结束当前录制。", flush=True)
                    recorder.stop(success=True)
                elif key == "c":
                    print("收到 c：按失败结束当前录制。", flush=True)
                    recorder.stop(success=False)
                elif key == "v":
                    print("收到 v：退出 recorder。", flush=True)
                    break
    finally:
        recorder.close()


if __name__ == "__main__":
    main()
