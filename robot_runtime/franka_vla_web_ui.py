#!/usr/bin/env python3
"""Local Web UI for Franka OpenVLA real-robot tests."""

from __future__ import annotations

import argparse
import html
import json
import os
import signal
import shutil
import subprocess
import sys
import threading
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, quote, unquote, urlparse


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "robot_runtime" / "franka_vla_interactive.py"
RUN_ROOT = ROOT / "robot_runtime" / "test_runs" / "web_ui"


class Runtime:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.process: subprocess.Popen[str] | None = None
        self.reset_process: subprocess.Popen[str] | None = None
        self.session_dir: Path | None = None
        self.log_lines: list[str] = []
        self.reader_thread: threading.Thread | None = None

    def append_log(self, line: str) -> None:
        with self.lock:
            self.log_lines.append(line.rstrip("\n"))
            self.log_lines = self.log_lines[-800:]

    def start(self, params: dict[str, str]) -> dict:
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                return {"ok": False, "error": "VLA process is already running"}

        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        session_dir = RUN_ROOT / f"session_{stamp}"
        session_dir.mkdir(parents=True, exist_ok=False)
        (session_dir / "runs").mkdir()

        local_port = params.get("local_port", "18778")
        max_velocity = params.get("max_velocity_trans", "0.045")
        max_delta = params.get("max_delta_trans", "0.0045")
        checkpoint = params.get("remote_checkpoint", "easy50000")
        max_steps = params.get("max_steps", "240")
        record_enabled = str(params.get("record_enabled", "true")).lower() not in {"0", "false", "no", "off"}

        cmd = [
            sys.executable,
            str(SCRIPT),
            "--remote-checkpoint",
            checkpoint,
            "--no-start-remote-server",
            "--local-port",
            local_port,
            "--max-velocity-trans",
            max_velocity,
            "--max-delta-trans",
            max_delta,
            "--max-steps",
            max_steps,
            "--state-jsonl",
            str(session_dir / "franka_vla_state.jsonl"),
            "--log-jsonl",
            str(session_dir / "vla_actions.jsonl"),
        ]
        if record_enabled:
            cmd += ["--record-root", str(session_dir / "runs")]
        env = os.environ.copy()
        process = subprocess.Popen(
            cmd,
            cwd=str(ROOT),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env=env,
        )
        with self.lock:
            self.process = process
            self.session_dir = session_dir
            self.log_lines = [f"$ {' '.join(cmd)}", f"[record_enabled={record_enabled}]"]
        self.reader_thread = threading.Thread(target=self._read_stdout, args=(process, session_dir), daemon=True)
        self.reader_thread.start()
        return {"ok": True, "pid": process.pid, "session_dir": str(session_dir)}

    def _read_stdout(self, process: subprocess.Popen[str], session_dir: Path) -> None:
        log_path = session_dir / "stdout.log"
        with log_path.open("a", encoding="utf-8") as out:
            assert process.stdout is not None
            for line in process.stdout:
                out.write(line)
                out.flush()
                self.append_log(line)
        code = process.wait()
        self.append_log(f"[process exited: {code}]")

    def send_key(self, key: str) -> dict:
        with self.lock:
            process = self.process
            reset_process = self.reset_process
        if key == "r" and (process is None or process.poll() is not None or process.stdin is None):
            if reset_process is not None and reset_process.poll() is None:
                return {"ok": False, "error": "reset is already running"}
            return self.start_standalone_reset()
        if process is None or process.poll() is not None or process.stdin is None:
            return {"ok": False, "error": "VLA process is not running"}
        if key == "r":
            payload = "r\n"
        elif key in {"s", "q"}:
            payload = f"{key}\n"
        else:
            return {"ok": False, "error": f"unsupported key: {key}"}
        process.stdin.write(payload)
        process.stdin.flush()
        self.append_log(f"[ui sent: {key}]")
        return {"ok": True}

    def start_standalone_reset(self) -> dict:
        session_dir = self.ensure_session_dir()
        cmd = [
            "sudo",
            "-n",
            str(ROOT / "safe_controls" / "build" / "reset_to_default_pose"),
            "192.168.0.110",
            str(ROOT / "safe_controls" / "config" / "franka_reset_default_q.txt"),
        ]
        process = subprocess.Popen(
            cmd,
            cwd=str(ROOT),
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
        )
        with self.lock:
            self.reset_process = process
        self.append_log(f"$ {' '.join(cmd)}")
        self.append_log("[ui standalone reset: auto-confirm Y]")
        if process.stdin is not None:
            process.stdin.write("Y\n")
            process.stdin.flush()
        thread = threading.Thread(target=self._read_reset_stdout, args=(process, session_dir), daemon=True)
        thread.start()
        return {"ok": True, "pid": process.pid}

    def ensure_session_dir(self) -> Path:
        with self.lock:
            if self.session_dir is not None:
                return self.session_dir
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        session_dir = RUN_ROOT / f"session_{stamp}_reset_only"
        session_dir.mkdir(parents=True, exist_ok=False)
        (session_dir / "runs").mkdir()
        with self.lock:
            self.session_dir = session_dir
        return session_dir

    def _read_reset_stdout(self, process: subprocess.Popen[str], session_dir: Path) -> None:
        log_path = session_dir / "reset_stdout.log"
        with log_path.open("a", encoding="utf-8") as out:
            assert process.stdout is not None
            for line in process.stdout:
                out.write(line)
                out.flush()
                self.append_log(line)
        code = process.wait()
        self.append_log(f"[reset exited: {code}]")

    def stop_process(self) -> dict:
        with self.lock:
            process = self.process
        if process is None or process.poll() is not None:
            return {"ok": True, "message": "not running"}
        try:
            if process.stdin is not None:
                process.stdin.write("q\n")
                process.stdin.flush()
            time.sleep(0.5)
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
            time.sleep(0.5)
            if process.poll() is None:
                process.terminate()
        except Exception as exc:
            return {"ok": False, "error": str(exc)}
        return {"ok": True}

    def status(self) -> dict:
        with self.lock:
            process = self.process
            reset_process = self.reset_process
            session_dir = self.session_dir
            lines = list(self.log_lines[-220:])
        running = process is not None and process.poll() is None
        reset_running = reset_process is not None and reset_process.poll() is None
        return {
            "ok": True,
            "running": running,
            "reset_running": reset_running,
            "pid": None if process is None else process.pid,
            "reset_pid": None if reset_process is None else reset_process.pid,
            "returncode": None if process is None else process.poll(),
            "reset_returncode": None if reset_process is None else reset_process.poll(),
            "session_dir": None if session_dir is None else str(session_dir),
            "log": "\n".join(lines),
            "records": list_records(session_dir),
            "all_records": list_all_records(),
        }


runtime = Runtime()


def list_records(session_dir: Path | None) -> list[dict]:
    if session_dir is None:
        return []
    runs = session_dir / "runs"
    if not runs.exists():
        return []
    records = []
    for path in sorted([p for p in runs.iterdir() if p.is_dir()], reverse=True):
        manifest = {}
        manifest_path = path / "manifest.json"
        if manifest_path.exists():
            try:
                manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            except Exception:
                manifest = {}
        frames = sorted((path / "frames").glob("*_policy.jpg")) if (path / "frames").exists() else []
        observations = path / "observations.jsonl"
        steps = path / "steps.jsonl"
        chunks = path / "chunks.jsonl"
        end_status = path / "end_status.json"
        end_status_data = {}
        if end_status.exists():
            try:
                end_status_data = json.loads(end_status.read_text(encoding="utf-8"))
            except Exception:
                end_status_data = {}
        run_id = quote(str(path.resolve().relative_to(RUN_ROOT.resolve())))
        records.append(
            {
                "name": path.name,
                "path": str(path),
                "run_id": run_id,
                "manifest": manifest,
                "frame_count": len(frames),
                "first_frame": rel_file_url(frames[0]) if frames else None,
                "last_frame": rel_file_url(frames[-1]) if frames else None,
                "observations": rel_file_url(observations) if observations.exists() else None,
                "steps": rel_file_url(steps) if steps.exists() else None,
                "chunks": rel_file_url(chunks) if chunks.exists() else None,
                "end_status": rel_file_url(end_status) if end_status.exists() else None,
                "end_status_data": end_status_data,
                "replay": f"/replay?run={run_id}",
            }
        )
    return records


def list_all_records() -> list[dict]:
    records: list[dict] = []
    if not RUN_ROOT.exists():
        return records
    for session in sorted([p for p in RUN_ROOT.iterdir() if p.is_dir()], reverse=True):
        records.extend(list_records(session))
    return records


def delete_record(run_id: str) -> dict:
    run = resolve_run(run_id)
    shutil.rmtree(run)
    return {"ok": True, "deleted": str(run)}


def read_jsonl(path: Path) -> list[dict]:
    rows = []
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


def resolve_run(run_id: str) -> Path:
    relative = unquote(run_id)
    path = (RUN_ROOT / relative).resolve()
    path.relative_to(RUN_ROOT.resolve())
    if not path.exists() or not path.is_dir():
        raise FileNotFoundError(relative)
    return path


def replay_payload(run_id: str) -> dict:
    run = resolve_run(run_id)
    manifest_path = run / "manifest.json"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8")) if manifest_path.exists() else {}
    steps = read_jsonl(run / "steps.jsonl")
    chunks = read_jsonl(run / "chunks.jsonl")
    end_status_path = run / "end_status.json"
    end_status = json.loads(end_status_path.read_text(encoding="utf-8")) if end_status_path.exists() else {}
    for row in steps:
        if row.get("policy_frame"):
            row["policy_frame_url"] = rel_file_url(run / row["policy_frame"])
        if row.get("camera_frame"):
            row["camera_frame_url"] = rel_file_url(run / row["camera_frame"])
    return {
        "ok": True,
        "run_id": quote(str(run.relative_to(RUN_ROOT.resolve()))),
        "name": run.name,
        "path": str(run),
        "manifest": manifest,
        "end_status": end_status,
        "steps": steps,
        "chunks": chunks,
    }


def rel_file_url(path: Path) -> str:
    rel = path.resolve().relative_to(RUN_ROOT.resolve())
    return "/files/" + "/".join(rel.parts)


class Handler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        if parsed.path == "/":
            self.send_html(INDEX_HTML)
        elif parsed.path == "/replay":
            self.send_html(REPLAY_HTML)
        elif parsed.path == "/api/status":
            self.send_json(runtime.status())
        elif parsed.path == "/api/replay":
            query = parse_qs(parsed.query)
            try:
                self.send_json(replay_payload(query.get("run", [""])[0]))
            except Exception as exc:
                self.send_json({"ok": False, "error": str(exc)})
        elif parsed.path.startswith("/files/"):
            self.send_file(parsed.path[len("/files/") :])
        else:
            self.send_error(404)

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        length = int(self.headers.get("content-length", "0"))
        body = self.rfile.read(length).decode("utf-8") if length else "{}"
        try:
            data = json.loads(body) if body.strip() else {}
        except json.JSONDecodeError:
            data = {key: values[-1] for key, values in parse_qs(body).items()}
        if parsed.path == "/api/start":
            self.send_json(runtime.start({str(k): str(v) for k, v in data.items()}))
        elif parsed.path == "/api/key":
            self.send_json(runtime.send_key(str(data.get("key", ""))))
        elif parsed.path == "/api/stop":
            self.send_json(runtime.stop_process())
        elif parsed.path == "/api/delete_record":
            try:
                self.send_json(delete_record(str(data.get("run", ""))))
            except Exception as exc:
                self.send_json({"ok": False, "error": str(exc)})
        else:
            self.send_error(404)

    def send_json(self, payload: dict) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(200)
        self.send_header("content-type", "application/json; charset=utf-8")
        self.send_header("content-length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_html(self, html_text: str) -> None:
        body = html_text.encode("utf-8")
        self.send_response(200)
        self.send_header("content-type", "text/html; charset=utf-8")
        self.send_header("content-length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_file(self, relative: str) -> None:
        try:
            path = (RUN_ROOT / relative).resolve()
            path.relative_to(RUN_ROOT.resolve())
        except Exception:
            self.send_error(403)
            return
        if not path.exists() or not path.is_file():
            self.send_error(404)
            return
        content_type = "image/jpeg" if path.suffix.lower() in {".jpg", ".jpeg"} else "text/plain; charset=utf-8"
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("content-type", content_type)
        self.send_header("content-length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, fmt: str, *args) -> None:
        return


INDEX_HTML = r"""<!doctype html>
<html lang="zh">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Franka OpenVLA Test UI</title>
  <style>
    body { margin: 0; font-family: system-ui, sans-serif; background: #f5f5f3; color: #1f2933; }
    header { padding: 14px 18px; background: #20262e; color: white; display: flex; justify-content: space-between; align-items: center; }
    main { display: grid; grid-template-columns: 360px 1fr; gap: 14px; padding: 14px; }
    section { background: white; border: 1px solid #d6d8dc; border-radius: 6px; padding: 12px; }
    label { display: block; font-size: 12px; color: #586272; margin: 10px 0 4px; }
    input { width: 100%; box-sizing: border-box; padding: 8px; border: 1px solid #c8ccd2; border-radius: 4px; }
    input[type=checkbox] { width: auto; }
    button { padding: 9px 12px; border: 1px solid #9aa3ad; border-radius: 4px; background: #f8fafc; cursor: pointer; margin: 4px 4px 4px 0; }
    button.primary { background: #1f6feb; color: white; border-color: #1f6feb; }
    button.danger { background: #c7372f; color: white; border-color: #c7372f; }
    button:disabled { opacity: 0.55; cursor: not-allowed; }
    pre { height: 420px; overflow: auto; background: #111820; color: #dbeafe; padding: 10px; border-radius: 4px; font-size: 12px; white-space: pre-wrap; }
    .status { font-weight: 600; }
    .records { display: grid; grid-template-columns: repeat(auto-fill, minmax(220px, 1fr)); gap: 10px; }
    .record { border: 1px solid #d6d8dc; border-radius: 6px; padding: 8px; }
    .record img { width: 100%; aspect-ratio: 1; object-fit: cover; background: #e5e7eb; border-radius: 4px; }
    .small { color: #667085; font-size: 12px; word-break: break-all; }
  </style>
</head>
<body>
  <header>
    <div>Franka OpenVLA Test UI</div>
    <div id="status" class="status">loading</div>
  </header>
  <main>
    <section>
      <h3>启动参数</h3>
      <label>checkpoint</label>
      <input id="remote_checkpoint" value="easy50000">
      <label>local port</label>
      <input id="local_port" value="18778">
      <label>max velocity trans (m/s)</label>
      <input id="max_velocity_trans" value="0.045">
      <label>max delta trans (m/step)</label>
      <input id="max_delta_trans" value="0.0045">
      <label>max steps</label>
      <input id="max_steps" value="240">
      <label><input id="record_enabled" type="checkbox" checked> 保存本次测试记录</label>
      <div style="margin-top:12px">
        <button class="primary" onclick="startProc()">启动连接</button>
        <button class="danger" onclick="stopProc()">停止进程</button>
      </div>
      <h3>机械臂操作</h3>
      <button onclick="sendKey('r')">r 恢复默认位姿</button>
      <button class="primary" onclick="sendKey('s')">开始录制 / 开始 VLA</button>
      <button class="danger" onclick="sendKey('q')">结束录制 / 停止 VLA</button>
      <p class="small">默认速度/单步位移按采集数据对齐：10 Hz、0.045 m/s、0.0045 m/step。r 会自动发送确认 Y；即使 VLA 子进程已退出，也会单独执行 reset。运行前仍需确认 Franka Desk Ready、FCI active、急停可触达。</p>
      <h3>当前 Session</h3>
      <div id="session" class="small"></div>
    </section>
    <section>
      <h3>终端日志</h3>
      <pre id="log"></pre>
    </section>
    <section style="grid-column: 1 / -1;">
      <h3>录制数据管理</h3>
      <p class="small">勾选“保存本次测试记录”后，每次点击“开始录制 / 开始 VLA”会生成一条记录；点击“结束录制 / 停止 VLA”会停止当前任务。</p>
      <div id="records" class="records"></div>
    </section>
  </main>
<script>
async function post(url, data) {
  const r = await fetch(url, {method:'POST', headers:{'content-type':'application/json'}, body: JSON.stringify(data || {})});
  return await r.json();
}
function params() {
  return {
    remote_checkpoint: document.getElementById('remote_checkpoint').value,
    local_port: document.getElementById('local_port').value,
    max_velocity_trans: document.getElementById('max_velocity_trans').value,
    max_delta_trans: document.getElementById('max_delta_trans').value,
    max_steps: document.getElementById('max_steps').value,
    record_enabled: document.getElementById('record_enabled').checked ? 'true' : 'false',
  };
}
async function startProc(){ const r = await post('/api/start', params()); if(!r.ok) alert(r.error); await refresh(); }
async function stopProc(){ await post('/api/stop', {}); await refresh(); }
async function sendKey(k){ const r = await post('/api/key', {key:k}); if(!r.ok) alert(r.error); await refresh(); }
async function deleteRecord(run, name){
  if(!confirm(`删除测试记录 ${name} ?`)) return;
  const r = await post('/api/delete_record', {run});
  if(!r.ok) alert(r.error);
  await refresh();
}
async function refresh(){
  const r = await fetch('/api/status'); const s = await r.json();
  const parts = [];
  parts.push(s.running ? `vla running pid=${s.pid}` : `vla stopped rc=${s.returncode}`);
  if (s.reset_running) parts.push(`reset running pid=${s.reset_pid}`);
  document.getElementById('status').textContent = parts.join(' | ');
  document.getElementById('session').textContent = s.session_dir || '';
  const log = document.getElementById('log');
  log.textContent = s.log || '';
  log.scrollTop = log.scrollHeight;
  const records = document.getElementById('records');
  records.innerHTML = '';
  for (const rec of s.all_records || s.records || []) {
    const div = document.createElement('div');
    div.className = 'record';
    div.innerHTML = `
      ${rec.last_frame ? `<a href="${rec.last_frame}" target="_blank"><img src="${rec.last_frame}"></a>` : '<div class="small">no frame</div>'}
      <div><b>${rec.name}</b></div>
      <div class="small">frames: ${rec.frame_count}</div>
      ${rec.end_status_data?.reason ? `<div class="small">end: ${rec.end_status_data.reason}, sent_step: ${rec.end_status_data.last_sent_step}</div>` : ''}
      ${rec.replay ? `<a class="small" href="${rec.replay}" target="_blank">回放 steps + action chunk</a><br>` : ''}
      ${rec.observations ? `<a class="small" href="${rec.observations}" target="_blank">observations.jsonl</a>` : ''}
      ${rec.steps ? `<br><a class="small" href="${rec.steps}" target="_blank">steps.jsonl</a>` : ''}
      ${rec.chunks ? `<br><a class="small" href="${rec.chunks}" target="_blank">chunks.jsonl</a>` : ''}
      ${rec.end_status ? `<br><a class="small" href="${rec.end_status}" target="_blank">end_status.json</a>` : ''}
      <br><button class="danger" onclick="deleteRecord('${rec.run_id}', '${rec.name.replace(/'/g, '')}')">删除记录</button>
    `;
    records.appendChild(div);
  }
}
setInterval(refresh, 1000);
refresh();
</script>
</body>
</html>
"""


REPLAY_HTML = r"""<!doctype html>
<html lang="zh">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Franka VLA Replay</title>
  <style>
    body { margin: 0; font-family: system-ui, sans-serif; background: #f5f5f3; color: #1f2933; }
    header { padding: 12px 16px; background: #20262e; color: white; display: flex; justify-content: space-between; align-items: center; }
    main { display: grid; grid-template-columns: minmax(320px, 520px) 1fr; gap: 14px; padding: 14px; }
    section { background: white; border: 1px solid #d6d8dc; border-radius: 6px; padding: 12px; }
    img { width: 100%; aspect-ratio: 1; object-fit: contain; background: #e5e7eb; border-radius: 4px; }
    pre { background: #111820; color: #dbeafe; padding: 10px; border-radius: 4px; overflow: auto; max-height: 520px; font-size: 12px; }
    button { padding: 8px 12px; border: 1px solid #9aa3ad; border-radius: 4px; background: #f8fafc; cursor: pointer; margin-right: 6px; }
    input[type=range] { width: 100%; }
    .small { color: #667085; font-size: 12px; word-break: break-all; }
    table { width: 100%; border-collapse: collapse; font-size: 12px; }
    th, td { border-bottom: 1px solid #e5e7eb; padding: 4px; text-align: right; }
    th:first-child, td:first-child { text-align: left; }
  </style>
</head>
<body>
  <header>
    <div>Franka VLA Replay</div>
    <a style="color:white" href="/">返回 UI</a>
  </header>
  <main>
    <section>
      <h3 id="title">loading</h3>
      <img id="frame">
      <div style="margin-top:10px">
        <button onclick="prevStep()">上一帧</button>
        <button onclick="nextStep()">下一帧</button>
      </div>
      <input id="slider" type="range" min="0" max="0" value="0" oninput="showStep(Number(this.value))">
      <div id="meta" class="small"></div>
    </section>
    <section>
      <h3>当前 Step</h3>
      <table id="stepTable"></table>
      <h3>当前 Action Chunk</h3>
      <div class="small" id="chunkMeta"></div>
      <pre id="chunkText"></pre>
    </section>
  </main>
<script>
let replay = null;
let current = 0;

function runId() {
  return new URLSearchParams(window.location.search).get('run') || '';
}
async function loadReplay() {
  const r = await fetch('/api/replay?run=' + encodeURIComponent(runId()));
  replay = await r.json();
  if (!replay.ok) {
    document.getElementById('title').textContent = replay.error || 'failed';
    return;
  }
  document.getElementById('title').textContent = replay.name;
  const slider = document.getElementById('slider');
  slider.max = Math.max(0, replay.steps.length - 1);
  showStep(0);
}
function fmt(v) {
  if (Array.isArray(v)) return '[' + v.map(x => Number(x).toFixed(4)).join(', ') + ']';
  if (typeof v === 'number') return Number(v).toFixed(5);
  return String(v ?? '');
}
function chunkFor(step) {
  return (replay.chunks || []).find(c => c.chunk_id === step.chunk_id) || null;
}
function showStep(i) {
  if (!replay || !replay.steps.length) return;
  current = Math.max(0, Math.min(i, replay.steps.length - 1));
  document.getElementById('slider').value = current;
  const step = replay.steps[current];
  document.getElementById('frame').src = step.policy_frame_url || step.camera_frame_url || '';
  document.getElementById('meta').textContent =
    `step ${step.step} / ${replay.steps.length - 1}, chunk ${step.chunk_id}, chunk_action_index ${step.chunk_action_index}, frame ${step.policy_frame || ''}`;
  const rows = [
    ['action_delta', step.action_delta],
    ['velocity_command', step.velocity_command],
    ['gripper_command', step.gripper_command],
    ['ee_xyz', step.proprio ? step.proprio.slice(7, 10) : null],
    ['gripper_width', step.proprio ? step.proprio[14] : null],
    ['timestamp_utc', step.timestamp_utc],
  ];
  document.getElementById('stepTable').innerHTML = rows.map(r => `<tr><td>${r[0]}</td><td>${fmt(r[1])}</td></tr>`).join('');
  const chunk = chunkFor(step);
  if (chunk) {
    document.getElementById('chunkMeta').textContent =
      `chunk_id=${chunk.chunk_id}, start_step=${chunk.start_step}, raw_shape=${chunk.chunk_summary?.raw_shape}, processed_shape=${chunk.chunk_summary?.processed_shape}`;
    document.getElementById('chunkText').textContent = JSON.stringify({
      raw_chunk: chunk.raw_chunk,
      processed_chunk: chunk.processed_chunk,
      summary: chunk.chunk_summary,
    }, null, 2);
  } else {
    document.getElementById('chunkMeta').textContent = 'no chunk for this step';
    document.getElementById('chunkText').textContent = '';
  }
}
function prevStep(){ showStep(current - 1); }
function nextStep(){ showStep(current + 1); }
window.addEventListener('keydown', e => {
  if (e.key === 'ArrowLeft') prevStep();
  if (e.key === 'ArrowRight') nextStep();
});
loadReplay();
</script>
</body>
</html>
"""


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8088)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    RUN_ROOT.mkdir(parents=True, exist_ok=True)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Franka VLA Web UI: http://{args.host}:{args.port}")
    print("Use the page buttons for r/s/q. Test records are saved under:", RUN_ROOT)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        runtime.stop_process()
        print("\nStopped.")


if __name__ == "__main__":
    main()
