#!/usr/bin/env python3
import argparse
import json
import shutil
import subprocess
import textwrap
from pathlib import Path


BUILDER_TEMPLATE = r'''"""TFDS/RLDS builder for Franka OpenVLA-OFT data."""
import json
from pathlib import Path

import numpy as np
import tensorflow_datasets as tfds


_CITATION = ""
_DESCRIPTION = "Franka Research 3 single-camera manipulation dataset for OpenVLA-OFT."


class {class_name}(tfds.core.GeneratorBasedBuilder):
    VERSION = tfds.core.Version("1.0.0")
    RELEASE_NOTES = {{"1.0.0": "Initial local Franka OpenVLA-OFT dataset."}}

    def _info(self):
        return self.dataset_info_from_configs(
            features=tfds.features.FeaturesDict({{
                "steps": tfds.features.Dataset({{
                    "observation": tfds.features.FeaturesDict({{
                        "image": tfds.features.Image(shape=(224, 224, 3), dtype=np.uint8),
                        "state": tfds.features.Tensor(shape=(15,), dtype=np.float32),
                        "proprio": tfds.features.Tensor(shape=(15,), dtype=np.float32),
                        "natural_language_instruction": tfds.features.Text(),
                    }}),
                    "action": tfds.features.Tensor(shape=(16, 7), dtype=np.float32),
                    "action_single": tfds.features.Tensor(shape=(7,), dtype=np.float32),
                    "discount": tfds.features.Scalar(dtype=np.float32),
                    "reward": tfds.features.Scalar(dtype=np.float32),
                    "is_first": tfds.features.Scalar(dtype=np.bool_),
                    "is_last": tfds.features.Scalar(dtype=np.bool_),
                    "is_terminal": tfds.features.Scalar(dtype=np.bool_),
                    "success": tfds.features.Scalar(dtype=np.bool_),
                    "timestamp": tfds.features.Scalar(dtype=np.float64),
                }}),
                "episode_metadata": tfds.features.FeaturesDict({{
                    "episode_id": tfds.features.Text(),
                    "file_path": tfds.features.Text(),
                    "success": tfds.features.Scalar(dtype=np.bool_),
                    "instruction": tfds.features.Text(),
                }}),
            }}),
            supervised_keys=None,
            homepage="",
            citation=_CITATION,
            description=_DESCRIPTION,
        )

    def _split_generators(self, dl_manager):
        return {{
            "train": self._generate_examples(Path(r"{intermediate_root}")),
        }}

    def _generate_examples(self, root):
        episodes = sorted(path for path in root.iterdir() if path.is_dir() and (path / "data.jsonl").exists())
        for episode_index, episode_dir in enumerate(episodes):
            metadata = json.loads((episode_dir / "metadata.json").read_text(encoding="utf-8"))
            rows = [
                json.loads(line)
                for line in (episode_dir / "data.jsonl").read_text(encoding="utf-8").splitlines()
                if line.strip()
            ]
            if not rows:
                continue
            steps = []
            for step_index, row in enumerate(rows):
                image_path = episode_dir / row["image_path"]
                action_chunk = row.get("action_chunk") or [row["action"] for _ in range(16)]
                steps.append({{
                    "observation": {{
                        "image": str(image_path),
                        "state": np.asarray(row["proprio"], dtype=np.float32),
                        "proprio": np.asarray(row["proprio"], dtype=np.float32),
                        "natural_language_instruction": row["instruction"],
                    }},
                    "action": np.asarray(action_chunk, dtype=np.float32),
                    "action_single": np.asarray(row["action"], dtype=np.float32),
                    "discount": np.float32(1.0),
                    "reward": np.float32(1.0 if row.get("done") and row.get("success") else 0.0),
                    "is_first": step_index == 0,
                    "is_last": bool(row.get("done", False)),
                    "is_terminal": bool(row.get("done", False)),
                    "success": bool(row.get("success", False)),
                    "timestamp": np.float64(row.get("timestamp", 0.0)),
                }})
            yield episode_dir.name, {{
                "steps": steps,
                "episode_metadata": {{
                    "episode_id": episode_dir.name,
                    "file_path": str(episode_dir),
                    "success": bool(metadata.get("success", False)),
                    "instruction": metadata.get("instruction", ""),
                }},
            }}
'''


def snake_to_camel(name: str) -> str:
    return "".join(part.capitalize() for part in name.split("_") if part)


def validate_intermediate(root: Path) -> list[dict]:
    episodes = []
    for episode_dir in sorted(path for path in root.iterdir() if path.is_dir()):
        data_path = episode_dir / "data.jsonl"
        metadata_path = episode_dir / "metadata.json"
        if not data_path.exists() or not metadata_path.exists():
            continue
        rows = [json.loads(line) for line in data_path.read_text(encoding="utf-8").splitlines() if line.strip()]
        if not rows:
            continue
        first = rows[0]
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        episodes.append(
            {
                "episode_id": episode_dir.name,
                "steps": len(rows),
                "success": bool(metadata.get("success", False)),
                "action_len": len(first.get("action", [])),
                "proprio_len": len(first.get("proprio", [])),
                "action_chunk_len": len(first.get("action_chunk", [])),
                "image_size": metadata.get("image_size") or [],
            }
        )
    return episodes


def write_builder(args: argparse.Namespace) -> dict:
    intermediate_root = args.input.expanduser().resolve()
    output_root = args.output_dir.expanduser().resolve()
    dataset_name = args.dataset_name
    package_dir = output_root / dataset_name
    package_dir.mkdir(parents=True, exist_ok=True)

    episodes = validate_intermediate(intermediate_root)
    if not episodes:
        raise SystemExit(f"no converted OpenVLA episodes found under {intermediate_root}")
    bad = [
        item
        for item in episodes
        if item["action_len"] != 7
        or item["proprio_len"] != 15
        or item["action_chunk_len"] != args.action_chunk_size
        or item["image_size"] != [224, 224]
    ]
    if bad:
        raise SystemExit(
            f"some episodes do not match image=224x224/action=7/proprio=15/chunk={args.action_chunk_size}: {bad[:3]}"
        )

    builder_name = f"{dataset_name}_dataset_builder.py"
    class_name = snake_to_camel(dataset_name)
    (package_dir / "__init__.py").write_text("", encoding="utf-8")
    (package_dir / builder_name).write_text(
        BUILDER_TEMPLATE.format(
            class_name=class_name,
            intermediate_root=str(intermediate_root),
        ),
        encoding="utf-8",
    )
    manifest = {
        "dataset_name": dataset_name,
        "builder_file": str(package_dir / builder_name),
        "intermediate_root": str(intermediate_root),
        "episodes": episodes,
        "num_episodes": len(episodes),
        "num_steps": sum(item["steps"] for item in episodes),
        "action_shape": [args.action_chunk_size, 7],
        "proprio_shape": [15],
        "image_shape": [224, 224, 3],
        "instruction": args.instruction,
        "build_command": f"cd {output_root} && tfds build {dataset_name}",
    }
    (package_dir / "rlds_manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    (package_dir / "README.md").write_text(
        textwrap.dedent(
            f"""\
            # {dataset_name}

            Local TFDS/RLDS builder generated from Franka OpenVLA intermediate data.

            Build on an environment with TensorFlow Datasets:

            ```bash
            cd {output_root}
            tfds build {dataset_name}
            ```

            Dataset shape:

            - `observation.image`: 224 x 224 RGB image
            - `observation.state` / `observation.proprio`: 15 floats
            - `action`: `{args.action_chunk_size} x 7` action chunk
            - `action_single`: current 7D action
            - `observation.natural_language_instruction`: task instruction
            """
        ),
        encoding="utf-8",
    )
    return manifest


def maybe_build(output_root: Path, dataset_name: str) -> None:
    if shutil.which("tfds") is None:
        raise SystemExit("tfds command not found. Install tensorflow-datasets in the training environment.")
    result = subprocess.run(
        ["tfds", "build", dataset_name],
        cwd=str(output_root),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        check=False,
    )
    print(result.stdout)
    if result.returncode != 0:
        raise SystemExit(result.returncode)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--input", type=Path, default=Path("datasets/openvla_intermediate"))
    parser.add_argument("--output-dir", type=Path, default=Path("datasets/rlds"))
    parser.add_argument("--dataset-name", default="franka_banana_rlds")
    parser.add_argument("--instruction", default="pick up the banana and place it into the plate")
    parser.add_argument("--action-chunk-size", type=int, default=16)
    parser.add_argument("--build", action="store_true", help="Run tfds build after writing the builder package.")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    manifest = write_builder(args)
    print(json.dumps(manifest, ensure_ascii=False, indent=2))
    if args.build:
        maybe_build(args.output_dir.expanduser().resolve(), args.dataset_name)


if __name__ == "__main__":
    main()
