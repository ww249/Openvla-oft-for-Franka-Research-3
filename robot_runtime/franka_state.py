#!/usr/bin/env python3
"""Read Franka state through the local safe_controls helper."""

from __future__ import annotations

import re
import subprocess
from dataclasses import dataclass
from pathlib import Path

import numpy as np


DEFAULT_READ_STATE_BINARY = Path("safe_controls/build/read_state_once")


@dataclass(frozen=True)
class FrankaState:
    q: np.ndarray
    robot_mode: str | None
    current_errors: str | None
    last_motion_errors: str | None
    raw_stdout: str


def _parse_field(text: str, name: str) -> str | None:
    match = re.search(rf"^{re.escape(name)}:\s*(.*)$", text, flags=re.MULTILINE)
    return match.group(1).strip() if match else None


def _parse_q(text: str) -> np.ndarray:
    match = re.search(r"^q:\s*\[([^\]]+)\]", text, flags=re.MULTILINE)
    if not match:
        raise ValueError("read_state_once output did not contain q")
    values = [float(item.strip()) for item in match.group(1).split(",")]
    if len(values) != 7:
        raise ValueError(f"expected 7 Franka joints, got {len(values)}")
    return np.asarray(values, dtype=np.float32)


def parse_read_state_output(stdout: str) -> FrankaState:
    return FrankaState(
        q=_parse_q(stdout),
        robot_mode=_parse_field(stdout, "robot_mode"),
        current_errors=_parse_field(stdout, "current_errors"),
        last_motion_errors=_parse_field(stdout, "last_motion_errors"),
        raw_stdout=stdout,
    )


def read_franka_state_once(
    robot_host: str,
    *,
    binary: Path = DEFAULT_READ_STATE_BINARY,
    timeout_seconds: float = 5.0,
) -> FrankaState:
    if not binary.exists():
        raise FileNotFoundError(f"read_state_once binary not found: {binary}")
    try:
        result = subprocess.run(
            [str(binary), robot_host],
            text=True,
            capture_output=True,
            timeout=timeout_seconds,
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise TimeoutError(
            f"timed out reading Franka state after {timeout_seconds:.1f}s"
        ) from exc
    if result.returncode != 0:
        stderr = result.stderr.strip()
        stdout = result.stdout.strip()
        detail = stderr or stdout or f"exit code {result.returncode}"
        raise RuntimeError(f"failed to read Franka state: {detail}")
    return parse_read_state_output(result.stdout)
