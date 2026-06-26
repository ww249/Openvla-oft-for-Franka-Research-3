#!/usr/bin/env python3
"""Utilities for inspecting DROID action chunks without commanding a robot."""

from __future__ import annotations

from typing import Any

import numpy as np


def _as_float_array(actions: Any) -> np.ndarray:
    array = np.asarray(actions, dtype=np.float32)
    if array.ndim != 2:
        raise ValueError(f"expected a 2D action chunk, got shape {array.shape}")
    if array.shape[1] < 8:
        raise ValueError(f"expected at least 8 action dims, got shape {array.shape}")
    if not np.all(np.isfinite(array)):
        raise ValueError("action chunk contains non-finite values")
    return array


def split_droid_action_chunk(actions: Any) -> tuple[np.ndarray, np.ndarray]:
    """Return DROID joint velocity and gripper streams.

    The OpenPI DROID policy outputs one chunk of actions. The first 7 columns
    are DROID joint-velocity style commands, and column 8 is the gripper signal.
    Extra columns, if ever present, are ignored here.
    """

    array = _as_float_array(actions)
    return array[:, :7], array[:, 7]


def clip_joint_velocity(joint_velocity: Any, max_abs: float = 0.03) -> np.ndarray:
    if max_abs <= 0:
        raise ValueError("max_abs must be positive")
    return np.clip(np.asarray(joint_velocity, dtype=np.float32), -max_abs, max_abs)


def binarize_gripper(raw_gripper: Any, threshold: float = 0.5) -> np.ndarray:
    return (np.asarray(raw_gripper, dtype=np.float32) > threshold).astype(np.float32)


def make_safe_preview(
    actions: Any,
    *,
    max_abs_joint_velocity: float = 0.03,
    gripper_threshold: float = 0.5,
) -> dict[str, Any]:
    joint_velocity, gripper = split_droid_action_chunk(actions)
    clipped_joint_velocity = clip_joint_velocity(
        joint_velocity, max_abs=max_abs_joint_velocity
    )
    gripper_binary = binarize_gripper(gripper, threshold=gripper_threshold)
    return {
        "max_abs_joint_velocity": float(max_abs_joint_velocity),
        "gripper_threshold": float(gripper_threshold),
        "first_raw_joint_velocity": joint_velocity[0].astype(float).tolist(),
        "first_clipped_joint_velocity": clipped_joint_velocity[0].astype(float).tolist(),
        "first_raw_gripper": float(gripper[0]),
        "first_binary_gripper": float(gripper_binary[0]),
        "clipped_joint_velocity_chunk": clipped_joint_velocity.astype(float).tolist(),
        "binary_gripper_chunk": gripper_binary.astype(float).tolist(),
    }


def summarize_droid_actions(
    actions: Any,
    *,
    max_abs_joint_velocity: float = 0.03,
    gripper_threshold: float = 0.5,
) -> dict[str, Any]:
    array = _as_float_array(actions)
    joint_velocity, gripper = split_droid_action_chunk(array)
    gripper_binary = binarize_gripper(gripper, threshold=gripper_threshold)
    joint_abs = np.abs(joint_velocity)

    return {
        "shape": [int(dim) for dim in array.shape],
        "raw_min": float(array.min()),
        "raw_max": float(array.max()),
        "raw_mean": float(array.mean()),
        "joint_velocity_min": float(joint_velocity.min()),
        "joint_velocity_max": float(joint_velocity.max()),
        "joint_velocity_absmax": float(joint_abs.max()),
        "joint_velocity_absmax_per_step": joint_abs.max(axis=1).astype(float).tolist(),
        "joint_velocity_absmax_per_joint": joint_abs.max(axis=0).astype(float).tolist(),
        "gripper_min": float(gripper.min()),
        "gripper_max": float(gripper.max()),
        "gripper_mean": float(gripper.mean()),
        "gripper_binary_open_count": int(gripper_binary.sum()),
        "safe_preview": make_safe_preview(
            array,
            max_abs_joint_velocity=max_abs_joint_velocity,
            gripper_threshold=gripper_threshold,
        ),
    }
