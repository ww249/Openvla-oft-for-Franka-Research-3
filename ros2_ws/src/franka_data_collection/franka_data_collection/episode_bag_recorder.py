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


DEFAULT_TOPICS = [
    "/teleop/action_json",
    "/joint_states",
    "/camera/image_raw",
    "/tf",
    "/tf_static",
    "/servo_node/status",
]


HELP = """
Episode bag recorder

  r    start a new episode
  s    stop current episode as success
  f    stop current episode as failure
  q    quit
"""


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


class EpisodeRecorder:
    def __init__(self, args: argparse.Namespace) -> None:
        self.output_dir = Path(args.output_dir).expanduser().resolve()
        self.task = args.task
        self.topics = args.topics
        self.storage = args.storage
        self.process: subprocess.Popen | None = None
        self.current: dict | None = None
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.manifest_path = self.output_dir / "episodes.jsonl"

    def start(self) -> None:
        if self.process is not None:
            print("episode already recording")
            return
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        episode_id = f"{timestamp}_{safe_name(self.task)[:40] or 'task'}"
        bag_dir = self.output_dir / episode_id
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
        self.process = subprocess.Popen(command, preexec_fn=os.setsid)
        self.current = {
            "episode_id": episode_id,
            "task": self.task,
            "bag_dir": str(bag_dir),
            "topics": self.topics,
            "storage": self.storage,
            "started_at": utc_now(),
            "command": command,
        }
        print(f"started {episode_id}")

    def stop(self, success: bool) -> None:
        if self.process is None or self.current is None:
            print("no active episode")
            return
        os.killpg(os.getpgid(self.process.pid), signal.SIGINT)
        self.process.wait(timeout=10)
        self.current["stopped_at"] = utc_now()
        self.current["success"] = bool(success)
        with self.manifest_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(self.current, ensure_ascii=False) + "\n")
        print(f"stopped {self.current['episode_id']} success={success}")
        self.process = None
        self.current = None

    def close(self) -> None:
        if self.process is not None:
            self.stop(success=False)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", default="datasets/rosbags")
    parser.add_argument("--task", required=True)
    parser.add_argument("--storage", default="sqlite3", choices=["sqlite3", "mcap"])
    parser.add_argument("--topics", nargs="+", default=DEFAULT_TOPICS)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    recorder = EpisodeRecorder(args)
    print(HELP)
    print(f"task: {args.task}")
    print(f"output: {Path(args.output_dir).expanduser().resolve()}")
    try:
        with RawTerminal():
            while True:
                key = RawTerminal.read_key(0.1)
                if key == "r":
                    recorder.start()
                elif key == "s":
                    recorder.stop(success=True)
                elif key == "f":
                    recorder.stop(success=False)
                elif key == "q":
                    break
    finally:
        recorder.close()


if __name__ == "__main__":
    main()
