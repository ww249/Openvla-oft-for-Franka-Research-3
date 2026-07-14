#!/usr/bin/env python3
"""Compare VLA predictions immediately before a user stop and after restart."""

from __future__ import annotations

import argparse
import html
import json
import math
from datetime import datetime
from pathlib import Path
from typing import Any


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_RUN_ROOT = ROOT / "robot_runtime" / "test_runs" / "hybrid_vla"


def read_json(path: Path) -> dict[str, Any]:
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return {}


def read_jsonl(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    if not path.exists():
        return rows
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if not line.strip():
            continue
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return rows


def run_dirs(root: Path) -> list[Path]:
    return sorted(
        [p for p in root.glob("20*") if p.is_dir() and (p / "steps.jsonl").exists()],
        key=lambda p: p.name,
    )


def resolve_run(value: str, root: Path) -> Path:
    path = Path(value)
    if not path.is_absolute():
        candidate = root / value
        path = candidate if candidate.exists() else ROOT / value
    path = path.resolve()
    if not path.exists() or not path.is_dir():
        raise FileNotFoundError(value)
    return path


def as_float_list(values: Any, n: int = 7) -> list[float]:
    if not isinstance(values, list):
        return [0.0] * n
    out = [float(x) for x in values[:n]]
    return out + [0.0] * max(0, n - len(out))


def action_norm(action: list[float]) -> float:
    return math.sqrt(sum(v * v for v in action[:3]))


def fmt_action(action: list[float]) -> str:
    labels = ["dx", "dy", "dz", "rx", "ry", "rz", "g"]
    return "[" + ", ".join(f"{k}={v:+.5f}" for k, v in zip(labels, action)) + "]"


def fmt_vector(values: Any, precision: int = 5) -> str:
    if not isinstance(values, list):
        return "N/A"
    return "[" + ", ".join(f"{float(v):.{precision}f}" for v in values) + "]"


def rel_to_report(path: str | None, report_path: Path) -> str | None:
    if not path:
        return None
    try:
        return Path(path).resolve().relative_to(report_path.parent.resolve()).as_posix()
    except ValueError:
        return Path(path).resolve().as_uri()


def gripper_label(value: float) -> str:
    if value <= -0.5:
        return "close"
    if value >= 0.5:
        return "open"
    return "hold"


def chunk_action(chunk: dict[str, Any], index: int, key: str = "processed_chunk") -> list[float] | None:
    rows = chunk.get(key)
    if not isinstance(rows, list) or not rows:
        return None
    index = max(0, min(index, len(rows) - 1))
    return as_float_list(rows[index])


def temporal_ensemble_action(chunks: list[dict[str, Any]], global_step: int, decay: float) -> list[float] | None:
    weighted: list[tuple[float, list[float]]] = []
    for chunk in chunks:
        start = int(chunk.get("start_step", 0))
        rows = chunk.get("processed_chunk")
        if not isinstance(rows, list):
            continue
        index = global_step - start
        if 0 <= index < len(rows):
            weighted.append((1.0, as_float_list(rows[index])))
    if not weighted:
        return None
    # Match ActionChunkPlanner: older valid chunks get decay**age, newest gets 1.
    total = 0.0
    result = [0.0] * 7
    count = len(weighted)
    for i, (_, action) in enumerate(weighted):
        age = count - 1 - i
        weight = decay**age
        total += weight
        for j in range(7):
            result[j] += weight * action[j]
    result = [v / total for v in result]
    result[6] = weighted[-1][1][6]
    return result


def summarize_run(path: Path) -> dict[str, Any]:
    steps = read_jsonl(path / "steps.jsonl")
    chunks = read_jsonl(path / "chunks.jsonl")
    end = read_json(path / "end_status.json")
    manifest = read_json(path / "manifest.json")
    return {
        "path": str(path),
        "name": path.name,
        "steps": steps,
        "chunks": chunks,
        "end": end,
        "manifest": manifest,
    }


def before_snapshot(run: dict[str, Any], decay: float) -> dict[str, Any]:
    steps = run["steps"]
    chunks = run["chunks"]
    if not steps or not chunks:
        raise ValueError(f"run has no steps/chunks: {run['path']}")
    last_step = steps[-1]
    last_global_step = int(last_step.get("step", len(steps) - 1))
    next_global_step = last_global_step + 1
    last_chunk = chunks[-1]
    last_chunk_start = int(last_chunk.get("start_step", 0))
    last_chunk_next_index = next_global_step - last_chunk_start
    last_executed = as_float_list(last_step.get("action_delta"))
    latest_next = chunk_action(last_chunk, last_chunk_next_index)
    ensemble_next = temporal_ensemble_action(chunks, next_global_step, decay)
    return {
        "run": run["name"],
        "path": run["path"],
        "end_reason": run["end"].get("reason"),
        "last_step": last_global_step,
        "last_camera_frame": str(Path(run["path"]) / last_step["camera_frame"]) if last_step.get("camera_frame") else None,
        "last_policy_frame": str(Path(run["path"]) / last_step["policy_frame"]) if last_step.get("policy_frame") else None,
        "last_executed_action": last_executed,
        "last_executed_velocity": as_float_list(last_step.get("velocity_command")),
        "last_executed_gripper": last_step.get("gripper_command"),
        "last_ee_xyz": (last_step.get("proprio") or [None] * 15)[7:10],
        "last_gripper_width": (last_step.get("proprio") or [None] * 15)[14],
        "last_chunk_id": last_chunk.get("chunk_id"),
        "last_chunk_camera_frame": str(Path(run["path"]) / last_chunk["camera_frame"]) if last_chunk.get("camera_frame") else None,
        "last_chunk_policy_frame": str(Path(run["path"]) / last_chunk["policy_frame"]) if last_chunk.get("policy_frame") else None,
        "last_chunk_input_proprio": last_chunk.get("proprio"),
        "last_chunk_input_ee_xyz": last_chunk.get("ee_xyz"),
        "last_chunk_input_gripper_width": last_chunk.get("gripper_width"),
        "last_chunk_model_input": last_chunk.get("model_input"),
        "last_chunk_model_output": last_chunk.get("model_output"),
        "last_chunk_start_step": last_chunk_start,
        "next_global_step_if_not_stopped": next_global_step,
        "next_index_in_last_chunk": last_chunk_next_index,
        "latest_chunk_next_action": latest_next,
        "temporal_ensemble_next_action": ensemble_next,
        "last_chunk_first_raw": chunk_action(last_chunk, 0, key="raw_chunk"),
        "last_chunk_first_processed": chunk_action(last_chunk, 0, key="processed_chunk"),
    }


def after_snapshot(run: dict[str, Any]) -> dict[str, Any]:
    steps = run["steps"]
    chunks = run["chunks"]
    if not steps or not chunks:
        raise ValueError(f"run has no steps/chunks: {run['path']}")
    first_step = steps[0]
    first_chunk = chunks[0]
    return {
        "run": run["name"],
        "path": run["path"],
        "first_step": first_step.get("step", 0),
        "first_camera_frame": str(Path(run["path"]) / first_step["camera_frame"]) if first_step.get("camera_frame") else None,
        "first_policy_frame": str(Path(run["path"]) / first_step["policy_frame"]) if first_step.get("policy_frame") else None,
        "first_executed_action": as_float_list(first_step.get("action_delta")),
        "first_executed_velocity": as_float_list(first_step.get("velocity_command")),
        "first_executed_gripper": first_step.get("gripper_command"),
        "first_ee_xyz": (first_step.get("proprio") or [None] * 15)[7:10],
        "first_gripper_width": (first_step.get("proprio") or [None] * 15)[14],
        "first_chunk_id": first_chunk.get("chunk_id"),
        "first_chunk_camera_frame": str(Path(run["path"]) / first_chunk["camera_frame"]) if first_chunk.get("camera_frame") else None,
        "first_chunk_policy_frame": str(Path(run["path"]) / first_chunk["policy_frame"]) if first_chunk.get("policy_frame") else None,
        "first_chunk_input_proprio": first_chunk.get("proprio"),
        "first_chunk_input_ee_xyz": first_chunk.get("ee_xyz"),
        "first_chunk_input_gripper_width": first_chunk.get("gripper_width"),
        "first_chunk_model_input": first_chunk.get("model_input"),
        "first_chunk_model_output": first_chunk.get("model_output"),
        "first_chunk_first_raw": chunk_action(first_chunk, 0, key="raw_chunk"),
        "first_chunk_first_processed": chunk_action(first_chunk, 0, key="processed_chunk"),
        "first_chunk_second_processed": chunk_action(first_chunk, 1, key="processed_chunk"),
        "first_chunk_summary": first_chunk.get("chunk_summary"),
    }


def action_delta(a: list[float] | None, b: list[float] | None) -> dict[str, Any]:
    if a is None or b is None:
        return {"available": False}
    diff = [float(b[i]) - float(a[i]) for i in range(7)]
    return {
        "available": True,
        "diff": diff,
        "l1": sum(abs(v) for v in diff),
        "trans_l2": math.sqrt(sum(v * v for v in diff[:3])),
        "gripper_changed": gripper_label(a[6]) != gripper_label(b[6]),
    }


def build_report(before_run: Path, after_run: Path, decay: float) -> dict[str, Any]:
    before = before_snapshot(summarize_run(before_run), decay)
    after = after_snapshot(summarize_run(after_run))
    before_expected = before["temporal_ensemble_next_action"] or before["latest_chunk_next_action"]
    after_first = after["first_executed_action"]
    return {
        "created": datetime.now().isoformat(timespec="seconds"),
        "before": before,
        "after": after,
        "diff_expected_before_vs_after_first": action_delta(before_expected, after_first),
        "diff_last_executed_vs_after_first": action_delta(before["last_executed_action"], after_first),
    }


def markdown(report: dict[str, Any]) -> str:
    before = report["before"]
    after = report["after"]
    diff1 = report["diff_expected_before_vs_after_first"]
    diff2 = report["diff_last_executed_vs_after_first"]
    lines = [
        "# VLA 断点前后预测对比",
        "",
        f"生成时间: {report['created']}",
        "",
        "## 对比对象",
        "",
        f"- 退出前 run: `{before['run']}`，结束原因: `{before['end_reason']}`，最后 step: `{before['last_step']}`",
        f"- 重新启用后 run: `{after['run']}`，第一 step: `{after['first_step']}`",
        "",
        "## 退出 VLA 前",
        "",
        f"- 最后实际执行 action: `{fmt_action(before['last_executed_action'])}`，gripper={before['last_executed_gripper']}",
        f"- 如果不退出，下一步 global_step: `{before['next_global_step_if_not_stopped']}`",
        f"- 最新 chunk 下一步 action: `{fmt_action(before['latest_chunk_next_action']) if before['latest_chunk_next_action'] else 'N/A'}`",
        f"- temporal ensemble 下一步 action: `{fmt_action(before['temporal_ensemble_next_action']) if before['temporal_ensemble_next_action'] else 'N/A'}`",
        f"- 退出前 ee_xyz: `{before['last_ee_xyz']}`，gripper_width={before['last_gripper_width']}",
        "",
        "## 重新启用 VLA 后",
        "",
        f"- 第一个 chunk raw0: `{fmt_action(after['first_chunk_first_raw']) if after['first_chunk_first_raw'] else 'N/A'}`",
        f"- 第一个 chunk processed0: `{fmt_action(after['first_chunk_first_processed']) if after['first_chunk_first_processed'] else 'N/A'}`",
        f"- 第一实际执行 action: `{fmt_action(after['first_executed_action'])}`，gripper={after['first_executed_gripper']}",
        f"- 重启后 ee_xyz: `{after['first_ee_xyz']}`，gripper_width={after['first_gripper_width']}",
        "",
        "## 关键差异",
        "",
    ]
    if diff1.get("available"):
        lines += [
            "- 退出前“下一步预计执行” vs 重启后“第一步执行”:",
            f"  - L1: `{diff1['l1']:.6f}`",
            f"  - trans_l2: `{diff1['trans_l2']:.6f}` m/step",
            f"  - gripper_changed: `{diff1['gripper_changed']}`",
            f"  - diff(after-before): `{fmt_action(diff1['diff'])}`",
        ]
    if diff2.get("available"):
        lines += [
            "- 退出前“最后已执行” vs 重启后“第一步执行”:",
            f"  - L1: `{diff2['l1']:.6f}`",
            f"  - trans_l2: `{diff2['trans_l2']:.6f}` m/step",
            f"  - gripper_changed: `{diff2['gripper_changed']}`",
            f"  - diff(after-before): `{fmt_action(diff2['diff'])}`",
        ]
    lines += [
        "",
        "## 解读",
        "",
        "- 如果重启后第一步 action 和退出前下一步预计 action 很接近，说明打断/重启主要改变的是控制历史或执行节奏，不是模型看法。",
        "- 如果差异很大，说明手动退出后环境状态、图像、proprio 或夹爪状态发生了关键变化，模型重新规划到了另一个阶段。",
        "- 特别关注 `g`、`dz`、以及 `dx/dy` 是否从持续移动变成停止/打开/上抬。",
        "",
    ]
    return "\n".join(lines)


def html_report(report: dict[str, Any], report_path: Path) -> str:
    before = report["before"]
    after = report["after"]
    diff1 = report["diff_expected_before_vs_after_first"]
    before_img = rel_to_report(before.get("last_chunk_policy_frame") or before.get("last_policy_frame"), report_path)
    after_img = rel_to_report(after.get("first_chunk_policy_frame") or after.get("first_policy_frame"), report_path)

    def esc(value: Any) -> str:
        return html.escape(str(value))

    def action_row(label: str, before_action: list[float] | None, after_action: list[float] | None) -> str:
        before_text = "N/A" if before_action is None else fmt_action(before_action)
        after_text = "N/A" if after_action is None else fmt_action(after_action)
        return (
            f"<tr><td>{esc(label)}</td>"
            f"<td><code>{esc(before_text)}</code></td>"
            f"<td><code>{esc(after_text)}</code></td></tr>"
        )

    def json_block(title: str, value: Any) -> str:
        if value is None:
            body = "N/A"
        else:
            body = json.dumps(value, indent=2, ensure_ascii=False)
        return f"<details><summary>{esc(title)}</summary><pre>{esc(body)}</pre></details>"

    rows = [
        action_row(
            "模型预测 raw0",
            before.get("last_chunk_first_raw"),
            after.get("first_chunk_first_raw"),
        ),
        action_row(
            "模型预测 processed0",
            before.get("last_chunk_first_processed"),
            after.get("first_chunk_first_processed"),
        ),
        action_row(
            "预计/实际执行 action",
            before.get("temporal_ensemble_next_action") or before.get("latest_chunk_next_action"),
            after.get("first_executed_action"),
        ),
        action_row(
            "上一/第一步实际执行 action",
            before.get("last_executed_action"),
            after.get("first_executed_action"),
        ),
        (
            "<tr><td>输入 ee_xyz</td>"
            f"<td><code>{esc(fmt_vector(before.get('last_chunk_input_ee_xyz')))}</code></td>"
            f"<td><code>{esc(fmt_vector(after.get('first_chunk_input_ee_xyz')))}</code></td></tr>"
        ),
        (
            "<tr><td>输入 gripper_width</td>"
            f"<td><code>{esc(before.get('last_chunk_input_gripper_width'))}</code></td>"
            f"<td><code>{esc(after.get('first_chunk_input_gripper_width'))}</code></td></tr>"
        ),
    ]
    diff_html = ""
    if diff1.get("available"):
        diff_html = (
            f"<p><b>预计执行差异</b>: L1={diff1['l1']:.6f}, "
            f"trans_l2={diff1['trans_l2']:.6f} m/step, "
            f"gripper_changed={diff1['gripper_changed']}, "
            f"diff=<code>{esc(fmt_action(diff1['diff']))}</code></p>"
        )
    return f"""<!doctype html>
<html lang="zh">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>VLA 断点输入输出对比</title>
  <style>
    body {{ margin: 0; font-family: system-ui, sans-serif; color: #1f2933; background: #f6f7f9; }}
    header {{ padding: 14px 18px; background: #20262e; color: white; }}
    main {{ padding: 14px; }}
    .grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 14px; }}
    section {{ background: white; border: 1px solid #d7dbe0; border-radius: 6px; padding: 12px; }}
    img {{ width: 100%; aspect-ratio: 1; object-fit: contain; background: #e5e7eb; border-radius: 4px; }}
    table {{ width: 100%; border-collapse: collapse; font-size: 13px; margin-top: 12px; }}
    th, td {{ border-bottom: 1px solid #e5e7eb; padding: 7px; vertical-align: top; text-align: left; }}
    code {{ white-space: pre-wrap; }}
    pre {{ white-space: pre-wrap; overflow: auto; max-height: 420px; background: #f3f4f6; padding: 10px; border-radius: 4px; }}
    details {{ margin-top: 10px; }}
    summary {{ cursor: pointer; font-weight: 600; }}
    .small {{ color: #667085; font-size: 12px; word-break: break-all; }}
  </style>
</head>
<body>
  <header>
    <h2>VLA 断点输入输出对比</h2>
    <div class="small">生成时间: {esc(report['created'])}</div>
  </header>
  <main>
    <div class="grid">
      <section>
        <h3>退出 VLA 前</h3>
        <div class="small">{esc(before['run'])} | last_step={esc(before['last_step'])} | end={esc(before['end_reason'])}</div>
        {f'<img src="{esc(before_img)}">' if before_img else '<div>no image</div>'}
      </section>
      <section>
        <h3>重新进入 VLA 后</h3>
        <div class="small">{esc(after['run'])} | first_step={esc(after['first_step'])}</div>
        {f'<img src="{esc(after_img)}">' if after_img else '<div>no image</div>'}
      </section>
    </div>
    <section style="margin-top:14px">
      <h3>输入和输出对比</h3>
      {diff_html}
      <table>
        <thead><tr><th>项目</th><th>退出前</th><th>重新进入后</th></tr></thead>
        <tbody>{''.join(rows)}</tbody>
      </table>
      <div class="grid" style="margin-top:14px">
        <section>
          <h4>退出前完整模型输入/输出</h4>
          {json_block('model_input', before.get('last_chunk_model_input'))}
          {json_block('model_output', before.get('last_chunk_model_output'))}
        </section>
        <section>
          <h4>重新进入后完整模型输入/输出</h4>
          {json_block('model_input', after.get('first_chunk_model_input'))}
          {json_block('model_output', after.get('first_chunk_model_output'))}
        </section>
      </div>
    </section>
  </main>
</body>
</html>
"""


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run-root", type=Path, default=DEFAULT_RUN_ROOT)
    parser.add_argument("--before", help="Run directory before user stop, name or path.")
    parser.add_argument("--after", help="Run directory after restarting VLA, name or path.")
    parser.add_argument("--latest-pair", action="store_true", help="Compare the latest two runs under --run-root.")
    parser.add_argument("--list", action="store_true", help="List available runs.")
    parser.add_argument("--ensemble-decay", type=float, default=0.6)
    parser.add_argument("--output", type=Path, default=ROOT / "robot_runtime" / "test_runs" / "breakpoint_compare_latest.md")
    args = parser.parse_args()

    runs = run_dirs(args.run_root)
    if args.list:
        for i, path in enumerate(runs, 1):
            steps = len(read_jsonl(path / "steps.jsonl"))
            chunks = len(read_jsonl(path / "chunks.jsonl"))
            end = read_json(path / "end_status.json").get("reason", "")
            print(f"{i:03d} {path.name} steps={steps} chunks={chunks} end={end}")
        return
    if args.latest_pair:
        if len(runs) < 2:
            raise SystemExit("not enough runs")
        before_run, after_run = runs[-2], runs[-1]
    else:
        if not args.before or not args.after:
            raise SystemExit("use --latest-pair or provide --before and --after")
        before_run = resolve_run(args.before, args.run_root)
        after_run = resolve_run(args.after, args.run_root)

    report = build_report(before_run, after_run, args.ensemble_decay)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(markdown(report), encoding="utf-8")
    json_path = args.output.with_suffix(".json")
    html_path = args.output.with_suffix(".html")
    json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    html_path.write_text(html_report(report, html_path), encoding="utf-8")
    print(f"wrote {args.output}")
    print(f"wrote {json_path}")
    print(f"wrote {html_path}")


if __name__ == "__main__":
    main()
