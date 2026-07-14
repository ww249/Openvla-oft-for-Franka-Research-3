#!/usr/bin/env python3
"""Small OpenVLA-OFT HTTP server for the Franka robot-side runtime.

This wrapper accepts plain JSON with a base64 JPEG image and 15D proprio, then
calls the OpenVLA-OFT inference utilities. It is intended to run on the GPU
server, while the Franka control PC talks to it through an SSH tunnel.
"""

from __future__ import annotations

import argparse
import base64
import io
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import numpy as np
import uvicorn
from fastapi import FastAPI
from PIL import Image

from experiments.robot.openvla_utils import (
    get_action_head,
    get_processor,
    get_proprio_projector,
    get_vla,
    get_vla_action,
)
from prismatic.vla.constants import ACTION_DIM, NUM_ACTIONS_CHUNK, PROPRIO_DIM


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8777)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--unnorm-key", required=True)
    parser.add_argument("--lora-rank", type=int, default=32)
    parser.add_argument("--center-crop", action=argparse.BooleanOptionalAction, default=True)
    return parser.parse_args()


def decode_rgb_image(payload: dict[str, Any]) -> np.ndarray:
    if "full_image" in payload:
        image = np.asarray(payload["full_image"], dtype=np.uint8)
    elif "image" in payload:
        raw = base64.b64decode(str(payload["image"]))
        image = np.asarray(Image.open(io.BytesIO(raw)).convert("RGB"), dtype=np.uint8)
    else:
        raise ValueError("payload must contain 'image' base64 JPEG or 'full_image'")
    if image.ndim != 3 or image.shape[2] != 3:
        raise ValueError(f"expected RGB image HxWx3, got {image.shape}")
    return image


def decode_state(payload: dict[str, Any]) -> np.ndarray:
    values = payload.get("state", payload.get("proprio"))
    state = np.asarray(values, dtype=np.float32)
    if state.shape != (PROPRIO_DIM,):
        raise ValueError(f"expected proprio shape ({PROPRIO_DIM},), got {state.shape}")
    if not np.isfinite(state).all():
        raise ValueError("proprio contains NaN or Inf")
    return state


class FrankaOpenVlaServer:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.cfg = SimpleNamespace(
            pretrained_checkpoint=str(args.checkpoint),
            load_in_8bit=False,
            load_in_4bit=False,
            use_film=False,
            lora_rank=args.lora_rank,
            num_images_in_input=1,
            use_proprio=True,
            use_l1_regression=True,
            use_diffusion=False,
            num_diffusion_steps_train=50,
            num_diffusion_steps_inference=50,
            center_crop=args.center_crop,
            unnorm_key=args.unnorm_key,
        )
        print("loading OpenVLA-OFT checkpoint:", args.checkpoint, flush=True)
        print("unnorm_key:", args.unnorm_key, flush=True)
        print("constants:", NUM_ACTIONS_CHUNK, ACTION_DIM, PROPRIO_DIM, flush=True)
        self.vla = get_vla(self.cfg)
        self.processor = get_processor(self.cfg)
        self.action_head = get_action_head(self.cfg, self.vla.llm_dim)
        self.proprio_projector = get_proprio_projector(self.cfg, self.vla.llm_dim, PROPRIO_DIM)

    def health(self) -> dict[str, Any]:
        return {
            "ok": True,
            "checkpoint": str(self.args.checkpoint),
            "unnorm_key": self.args.unnorm_key,
            "num_actions_chunk": NUM_ACTIONS_CHUNK,
            "action_dim": ACTION_DIM,
            "proprio_dim": PROPRIO_DIM,
        }

    def act(self, payload: dict[str, Any]) -> dict[str, Any]:
        image = decode_rgb_image(payload)
        state = decode_state(payload)
        instruction = str(payload.get("instruction", payload.get("prompt", ""))).strip()
        if not instruction:
            raise ValueError("payload must contain instruction or prompt")
        action = np.asarray(
            get_vla_action(
                self.cfg,
                self.vla,
                self.processor,
                {"full_image": image, "state": state.copy()},
                instruction,
                action_head=self.action_head,
                proprio_projector=self.proprio_projector,
                use_film=False,
            ),
            dtype=np.float32,
        )
        if action.shape != (NUM_ACTIONS_CHUNK, ACTION_DIM):
            raise ValueError(f"expected action shape ({NUM_ACTIONS_CHUNK},{ACTION_DIM}), got {action.shape}")
        if not np.isfinite(action).all():
            raise ValueError("model returned NaN or Inf")
        return {
            "actions": action.astype(float).tolist(),
            "shape": [int(action.shape[0]), int(action.shape[1])],
            "min": float(action.min()),
            "max": float(action.max()),
        }


def main() -> None:
    args = parse_args()
    server = FrankaOpenVlaServer(args)
    app = FastAPI()

    @app.get("/health")
    def health() -> dict[str, Any]:
        return server.health()

    @app.post("/act")
    def act(payload: dict[str, Any]) -> dict[str, Any]:
        return server.act(payload)

    uvicorn.run(app, host=args.host, port=args.port)


if __name__ == "__main__":
    main()
