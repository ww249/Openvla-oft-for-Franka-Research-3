#!/usr/bin/env python3
"""One-command recorder for VLA stop/restart breakpoint comparisons."""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from datetime import datetime
from pathlib import Path

from franka_vla_breakpoint_compare import build_report, html_report, markdown, read_jsonl


ROOT = Path(__file__).resolve().parents[1]
SESSION_ROOT = ROOT / "robot_runtime" / "test_runs" / "breakpoint_sessions"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Record VLA stop/restart breakpoints and compare adjacent VLA runs.")
    parser.add_argument("--remote-checkpoint", default="easy50000")
    parser.add_argument("--local-port", type=int, default=18778)
    parser.add_argument("--max-velocity-trans", type=float, default=None)
    parser.add_argument("--max-delta-trans", type=float, default=0.0045)
    parser.add_argument("--action-scale", type=float, default=1.0)
    parser.add_argument("--temporal-mode", choices=["latest", "open_loop", "temporal_ensemble"], default="temporal_ensemble")
    parser.add_argument("--replan-steps", type=int, default=2)
    parser.add_argument("--camera-warmup-seconds", type=float, default=3.0)
    parser.add_argument("--executor-max-runtime", type=float, default=1200.0)
    parser.add_argument("--max-steps", type=int, default=120)
    parser.add_argument("--ensemble-decay", type=float, default=0.6)
    parser.add_argument("--record-every-step", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--gripper-open-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-close-confirm-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--gripper-release-lockout-steps", type=int, default=0, help=argparse.SUPPRESS)
    parser.add_argument("--session-name", default=None)
    parser.add_argument("--skip-sudo-v", action="store_true")
    return parser.parse_args()


def make_session_dir(args: argparse.Namespace) -> Path:
    name = args.session_name or datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = SESSION_ROOT / name
    index = 1
    while session_dir.exists():
        index += 1
        session_dir = SESSION_ROOT / f"{name}_{index}"
    (session_dir / "runs").mkdir(parents=True, exist_ok=False)
    return session_dir


def run_hybrid(args: argparse.Namespace, session_dir: Path) -> int:
    cmd = [
        sys.executable,
        str(ROOT / "robot_runtime" / "franka_keyboard_vla_hybrid.py"),
        "--remote-checkpoint",
        args.remote_checkpoint,
        "--local-port",
        str(args.local_port),
        "--max-delta-trans",
        f"{args.max_delta_trans:g}",
        "--action-scale",
        f"{args.action_scale:g}",
        "--temporal-mode",
        args.temporal_mode,
        "--replan-steps",
        str(args.replan_steps),
        "--camera-warmup-seconds",
        f"{args.camera_warmup_seconds:g}",
        "--executor-max-runtime",
        f"{args.executor_max_runtime:g}",
        "--max-steps",
        str(args.max_steps),
        "--ensemble-decay",
        f"{args.ensemble_decay:g}",
        "--vla-record-root",
        str(session_dir / "runs"),
        "--state-jsonl",
        str(session_dir / "franka_hybrid_state.jsonl"),
    ]
    if args.record_every_step:
        cmd.append("--record-every-step")
    else:
        cmd.append("--no-record-every-step")
    if args.max_velocity_trans is not None:
        cmd.extend(["--max-velocity-trans", f"{args.max_velocity_trans:g}"])
    if args.skip_sudo_v:
        cmd.append("--skip-sudo-v")
    print("\nVLA 断点测试录制器")
    print("操作流程:")
    print("  1. 手动模式下移动机械臂，按 v 进入 VLA。")
    print("  2. 想看断点时，在 VLA 运行中按 q 退出 VLA。")
    print("  3. 手动调整后再次按 v 进入 VLA。")
    print("  4. 全部测试结束后，在手动模式按 q 结束录制。")
    print("\n结束后会自动比较每一对相邻 VLA run：退出前预测 vs 重新启用后预测。")
    print(f"session: {session_dir}")
    print("$ " + " ".join(cmd), flush=True)
    return subprocess.run(cmd, cwd=ROOT).returncode


def valid_run_dirs(runs_dir: Path) -> list[Path]:
    runs = []
    for path in sorted(runs_dir.glob("20*")):
        if not path.is_dir():
            continue
        steps = read_jsonl(path / "steps.jsonl")
        chunks = read_jsonl(path / "chunks.jsonl")
        if steps and chunks:
            runs.append(path)
    return runs


def write_session_summary(session_dir: Path, runs: list[Path], reports: list[Path], returncode: int) -> None:
    payload = {
        "created": datetime.now().isoformat(timespec="seconds"),
        "returncode": returncode,
        "runs": [str(path) for path in runs],
        "reports": [str(path) for path in reports],
    }
    (session_dir / "summary.json").write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    lines = [
        "# VLA 断点测试录制总结",
        "",
        f"session: `{session_dir}`",
        f"hybrid returncode: `{returncode}`",
        "",
        "## VLA runs",
        "",
    ]
    for i, run in enumerate(runs, 1):
        steps = len(read_jsonl(run / "steps.jsonl"))
        chunks = len(read_jsonl(run / "chunks.jsonl"))
        lines.append(f"{i}. `{run.name}` steps={steps}, chunks={chunks}")
    lines += ["", "## 自动生成的断点对比", ""]
    if reports:
        for report in reports:
            lines.append(f"- `{report.name}`")
            html_path = report.with_suffix(".html")
            if html_path.exists():
                lines.append(f"  - 可视化: `{html_path.name}`")
    else:
        lines.append("- VLA run 少于 2 条，无法比较。至少需要：进入 VLA -> q 退出 -> 再次 v 进入。")
    lines.append("")
    (session_dir / "summary.md").write_text("\n".join(lines), encoding="utf-8")


def generate_reports(args: argparse.Namespace, session_dir: Path, returncode: int) -> list[Path]:
    runs = valid_run_dirs(session_dir / "runs")
    reports_dir = session_dir / "reports"
    reports_dir.mkdir(exist_ok=True)
    reports: list[Path] = []
    for index, (before, after) in enumerate(zip(runs, runs[1:]), 1):
        report = build_report(before, after, args.ensemble_decay)
        md_path = reports_dir / f"breakpoint_{index:02d}_{before.name}_TO_{after.name}.md"
        json_path = md_path.with_suffix(".json")
        html_path = md_path.with_suffix(".html")
        md_path.write_text(markdown(report), encoding="utf-8")
        json_path.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        html_path.write_text(html_report(report, html_path), encoding="utf-8")
        reports.append(md_path)
    write_session_summary(session_dir, runs, reports, returncode)
    return reports


def main() -> None:
    args = parse_args()
    session_dir = make_session_dir(args)
    returncode = run_hybrid(args, session_dir)
    reports = generate_reports(args, session_dir, returncode)
    print("\n录制结束。")
    print(f"session: {session_dir}")
    print(f"summary: {session_dir / 'summary.md'}")
    if reports:
        print("断点对比报告:")
        for report in reports:
            print(f"  {report}")
            print(f"  {report.with_suffix('.html')}")
    else:
        print("没有生成断点对比：本次至少需要两段 VLA run。")
    raise SystemExit(returncode)


if __name__ == "__main__":
    main()
