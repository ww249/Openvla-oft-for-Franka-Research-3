#!/usr/bin/env python3
"""Diagnostic UI for comparing Franka OpenVLA rollout records."""

from __future__ import annotations

import argparse
import html
import json
import math
import shutil
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, quote, unquote, urlparse


ROOT = Path(__file__).resolve().parents[1]
TEST_ROOT = ROOT / "robot_runtime" / "test_runs"
SCAN_ROOTS = [
    TEST_ROOT / "hybrid_vla",
    TEST_ROOT / "manual_cli",
    TEST_ROOT / "web_ui",
]
META_NAME = "diagnostic_label.json"


def read_json(path: Path) -> dict:
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return {}


def write_json(path: Path, payload: dict) -> None:
    path.write_text(json.dumps(payload, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def read_jsonl(path: Path) -> list[dict]:
    rows: list[dict] = []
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


def is_run_dir(path: Path) -> bool:
    return (path / "steps.jsonl").exists() or (path / "chunks.jsonl").exists() or (path / "manifest.json").exists()


def iter_run_dirs() -> list[Path]:
    runs: list[Path] = []
    for root in SCAN_ROOTS:
        if not root.exists():
            continue
        for path in root.rglob("*"):
            if path.is_dir() and is_run_dir(path):
                runs.append(path)
    return sorted(set(runs), key=lambda p: p.stat().st_mtime, reverse=True)


def run_id_for(path: Path) -> str:
    return quote(str(path.resolve().relative_to(TEST_ROOT.resolve())))


def resolve_run(run_id: str) -> Path:
    rel = unquote(run_id)
    path = (TEST_ROOT / rel).resolve()
    path.relative_to(TEST_ROOT.resolve())
    if not path.exists() or not path.is_dir() or not is_run_dir(path):
        raise FileNotFoundError(rel)
    return path


def file_url(path: Path) -> str:
    rel = path.resolve().relative_to(TEST_ROOT.resolve())
    return "/files/" + "/".join(quote(part) for part in rel.parts)


def first_last_frame(path: Path) -> tuple[str | None, str | None, int]:
    frames = sorted((path / "frames").glob("*_policy.jpg")) if (path / "frames").exists() else []
    first = file_url(frames[0]) if frames else None
    last = file_url(frames[-1]) if frames else None
    return first, last, len(frames)


def vector_norm(values) -> float:
    if not isinstance(values, list):
        return 0.0
    return math.sqrt(sum(float(x) * float(x) for x in values[:3]))


def summarize_run(path: Path) -> dict:
    steps = read_jsonl(path / "steps.jsonl")
    chunks = read_jsonl(path / "chunks.jsonl")
    manifest = read_json(path / "manifest.json")
    end_status = read_json(path / "end_status.json")
    label = read_json(path / META_NAME)
    first_frame, last_frame, frame_count = first_last_frame(path)
    close_count = sum(1 for s in steps if s.get("gripper_command") == "close")
    open_count = sum(1 for s in steps if s.get("gripper_command") == "open")
    zero_count = 0
    z_down_count = 0
    z_up_count = 0
    max_step_norm = 0.0
    for step in steps:
        action = step.get("action_delta") or []
        norm = vector_norm(action)
        max_step_norm = max(max_step_norm, norm)
        if norm < 1e-6 and abs(float((action + [0] * 7)[6])) < 1e-6:
            zero_count += 1
        if len(action) >= 3 and float(action[2]) < -0.0005:
            z_down_count += 1
        if len(action) >= 3 and float(action[2]) > 0.0005:
            z_up_count += 1
    return {
        "run_id": run_id_for(path),
        "name": path.name,
        "path": str(path),
        "root": str(path.parent.relative_to(TEST_ROOT)),
        "mtime": datetime.fromtimestamp(path.stat().st_mtime).isoformat(timespec="seconds"),
        "label": label,
        "manifest": manifest,
        "end_status": end_status,
        "steps": len(steps),
        "chunks": len(chunks),
        "frames": frame_count,
        "first_frame": first_frame,
        "last_frame": last_frame,
        "close_count": close_count,
        "open_count": open_count,
        "zero_count": zero_count,
        "z_down_count": z_down_count,
        "z_up_count": z_up_count,
        "max_step_norm": max_step_norm,
    }


def list_runs() -> list[dict]:
    return [summarize_run(path) for path in iter_run_dirs()]


def annotate(run_id: str, payload: dict) -> dict:
    path = resolve_run(run_id)
    label = {
        "updated_utc": datetime.now(timezone.utc).isoformat(),
        "trial": str(payload.get("trial", "")).strip(),
        "kind": str(payload.get("kind", "")).strip(),
        "stage": str(payload.get("stage", "")).strip(),
        "result": str(payload.get("result", "")).strip(),
        "notes": str(payload.get("notes", "")).strip(),
    }
    write_json(path / META_NAME, label)
    return {"ok": True, "label": label}


def replay_payload(run_id: str) -> dict:
    path = resolve_run(run_id)
    steps = read_jsonl(path / "steps.jsonl")
    chunks = read_jsonl(path / "chunks.jsonl")
    for step in steps:
        if step.get("policy_frame"):
            step["policy_frame_url"] = file_url(path / step["policy_frame"])
        if step.get("camera_frame"):
            step["camera_frame_url"] = file_url(path / step["camera_frame"])
    return {
        "ok": True,
        "run": summarize_run(path),
        "steps": steps,
        "chunks": chunks,
    }


def compare_payload(a_id: str, b_id: str) -> dict:
    a = replay_payload(a_id)
    b = replay_payload(b_id)
    a_steps = a["steps"]
    b_steps = b["steps"]
    n = min(len(a_steps), len(b_steps))
    rows = []
    for i in range(n):
        sa = a_steps[i]
        sb = b_steps[i]
        aa = sa.get("action_delta") or [0] * 7
        ab = sb.get("action_delta") or [0] * 7
        pa = sa.get("proprio") or []
        pb = sb.get("proprio") or []
        action_l1 = sum(abs(float(aa[j]) - float(ab[j])) for j in range(min(7, len(aa), len(ab))))
        ee_l2 = None
        if len(pa) >= 10 and len(pb) >= 10:
            ee_l2 = math.sqrt(sum((float(pa[j]) - float(pb[j])) ** 2 for j in range(7, 10)))
        rows.append(
            {
                "i": i,
                "a_step": sa.get("step"),
                "b_step": sb.get("step"),
                "a_frame": sa.get("policy_frame_url") or sa.get("camera_frame_url"),
                "b_frame": sb.get("policy_frame_url") or sb.get("camera_frame_url"),
                "a_action": aa,
                "b_action": ab,
                "a_gripper": sa.get("gripper_command"),
                "b_gripper": sb.get("gripper_command"),
                "action_l1": action_l1,
                "ee_l2": ee_l2,
                "a_ee": pa[7:10] if len(pa) >= 10 else None,
                "b_ee": pb[7:10] if len(pb) >= 10 else None,
            }
        )
    mean_action_l1 = sum(r["action_l1"] for r in rows) / n if n else 0.0
    mean_ee_l2 = sum(r["ee_l2"] for r in rows if r["ee_l2"] is not None) / max(1, sum(1 for r in rows if r["ee_l2"] is not None))
    return {
        "ok": True,
        "a": a["run"],
        "b": b["run"],
        "n": n,
        "summary": {
            "mean_action_l1": mean_action_l1,
            "mean_ee_l2": mean_ee_l2,
            "a_steps": len(a_steps),
            "b_steps": len(b_steps),
        },
        "rows": rows,
    }


def delete_run(run_id: str) -> dict:
    path = resolve_run(run_id)
    shutil.rmtree(path)
    return {"ok": True}


class Handler(BaseHTTPRequestHandler):
    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        try:
            if parsed.path == "/":
                self.send_html(INDEX_HTML)
            elif parsed.path == "/replay":
                self.send_html(REPLAY_HTML)
            elif parsed.path == "/compare":
                self.send_html(COMPARE_HTML)
            elif parsed.path == "/api/runs":
                self.send_json({"ok": True, "runs": list_runs()})
            elif parsed.path == "/api/replay":
                q = parse_qs(parsed.query)
                self.send_json(replay_payload(q.get("run", [""])[0]))
            elif parsed.path == "/api/compare":
                q = parse_qs(parsed.query)
                self.send_json(compare_payload(q.get("a", [""])[0], q.get("b", [""])[0]))
            elif parsed.path.startswith("/files/"):
                self.send_file(parsed.path[len("/files/") :])
            else:
                self.send_error(404)
        except Exception as exc:
            self.send_json({"ok": False, "error": str(exc)})

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        length = int(self.headers.get("content-length", "0"))
        body = self.rfile.read(length).decode("utf-8") if length else "{}"
        try:
            data = json.loads(body) if body.strip() else {}
        except json.JSONDecodeError:
            data = {k: v[-1] for k, v in parse_qs(body).items()}
        try:
            if parsed.path == "/api/annotate":
                self.send_json(annotate(str(data.get("run", "")), data))
            elif parsed.path == "/api/delete":
                self.send_json(delete_run(str(data.get("run", ""))))
            else:
                self.send_error(404)
        except Exception as exc:
            self.send_json({"ok": False, "error": str(exc)})

    def send_json(self, payload: dict) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(200)
        self.send_header("content-type", "application/json; charset=utf-8")
        self.send_header("content-length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def send_html(self, text: str) -> None:
        data = text.encode("utf-8")
        self.send_response(200)
        self.send_header("content-type", "text/html; charset=utf-8")
        self.send_header("content-length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def send_file(self, rel: str) -> None:
        parts = [unquote(p) for p in rel.split("/") if p]
        path = TEST_ROOT.joinpath(*parts).resolve()
        path.relative_to(TEST_ROOT.resolve())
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
  <title>Franka VLA 诊断采集器</title>
  <style>
    body { margin:0; font-family: system-ui, sans-serif; background:#f6f7f9; color:#1f2933; }
    header { padding:14px 18px; background:#1f2933; color:white; display:flex; justify-content:space-between; align-items:center; }
    main { padding:14px; }
    .toolbar, .panel { background:white; border:1px solid #d7dbe0; border-radius:6px; padding:12px; margin-bottom:12px; }
    .grid { display:grid; grid-template-columns:repeat(auto-fill,minmax(280px,1fr)); gap:10px; }
    .run { background:white; border:1px solid #d7dbe0; border-radius:6px; padding:8px; }
    .run img { width:100%; aspect-ratio:1; object-fit:contain; background:#e5e7eb; border-radius:4px; }
    label { display:block; font-size:12px; color:#5f6b7a; margin-top:6px; }
    input, select, textarea { width:100%; box-sizing:border-box; padding:7px; border:1px solid #ccd2d8; border-radius:4px; }
    textarea { min-height:54px; }
    button { padding:8px 10px; border:1px solid #9aa3ad; background:#f8fafc; border-radius:4px; cursor:pointer; margin:4px 4px 0 0; }
    button.primary { background:#1f6feb; color:white; border-color:#1f6feb; }
    button.danger { background:#c7372f; color:white; border-color:#c7372f; }
    .small { color:#667085; font-size:12px; word-break:break-all; }
    .pill { display:inline-block; padding:2px 6px; border-radius:999px; background:#eef2f7; margin:2px; font-size:12px; }
  </style>
</head>
<body>
<header>
  <div>Franka VLA 诊断采集器</div>
  <div class="small" style="color:#dbeafe">标注全自动失败和分阶段成功，然后做逐帧对比</div>
</header>
<main>
  <section class="toolbar">
    <b>使用方式</b>
    <div class="small">1. 用 hybrid 控制程序测试；每次按 v 进入 VLA 都会在 hybrid_vla 下生成一条记录。2. 在这里给记录标注 trial / kind / stage / result。3. 选择一条全自动失败和一条分阶段成功，点击对比。</div>
    <div style="margin-top:8px">
      <select id="filterKind">
        <option value="">全部 kind</option>
        <option value="full_auto">full_auto 全自动</option>
        <option value="segmented">segmented 分阶段</option>
        <option value="manual_stage">manual_stage 手动阶段后VLA</option>
      </select>
      <button onclick="loadRuns()">刷新</button>
      <button class="primary" onclick="openCompare()">对比选中 A/B</button>
    </div>
  </section>
  <section class="panel">
    <div id="summary" class="small"></div>
    <div id="runs" class="grid"></div>
  </section>
</main>
<script>
let runs = [];
let selectedA = '';
let selectedB = '';
async function post(url, data) {
  const r = await fetch(url, {method:'POST', headers:{'content-type':'application/json'}, body:JSON.stringify(data||{})});
  return await r.json();
}
function esc(s){ return String(s ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c])); }
async function loadRuns(){
  const r = await fetch('/api/runs');
  const data = await r.json();
  runs = data.runs || [];
  render();
}
function render(){
  const kind = document.getElementById('filterKind').value;
  const shown = runs.filter(r => !kind || r.label?.kind === kind);
  document.getElementById('summary').textContent = `共 ${runs.length} 条，当前显示 ${shown.length} 条`;
  const root = document.getElementById('runs');
  root.innerHTML = '';
  for (const r of shown) {
    const label = r.label || {};
    const div = document.createElement('div');
    div.className = 'run';
    div.innerHTML = `
      ${r.last_frame ? `<img src="${r.last_frame}">` : '<div class="small">no frame</div>'}
      <b>${esc(r.name)}</b>
      <div class="small">${esc(r.root)} | ${esc(r.mtime)}</div>
      <div>
        <span class="pill">${esc(label.kind || 'unlabeled')}</span>
        <span class="pill">${esc(label.stage || 'no-stage')}</span>
        <span class="pill">${esc(label.result || 'no-result')}</span>
      </div>
      <div class="small">steps=${r.steps}, chunks=${r.chunks}, frames=${r.frames}, end=${esc(r.end_status?.reason || '')}</div>
      <div class="small">close=${r.close_count}, open=${r.open_count}, z_down=${r.z_down_count}, z_up=${r.z_up_count}, zero=${r.zero_count}</div>
      <label>trial</label><input id="trial_${r.run_id}" value="${esc(label.trial || '')}">
      <label>kind</label>
      <select id="kind_${r.run_id}">
        ${['','full_auto','segmented','manual_stage'].map(v => `<option value="${v}" ${label.kind===v?'selected':''}>${v}</option>`).join('')}
      </select>
      <label>stage</label>
      <select id="stage_${r.run_id}">
        ${['','approach','descend','grasp','lift','move_to_plate','place_open','full_rollout'].map(v => `<option value="${v}" ${label.stage===v?'selected':''}>${v}</option>`).join('')}
      </select>
      <label>result</label>
      <select id="result_${r.run_id}">
        ${['','success','fail','interrupted','collision_risk'].map(v => `<option value="${v}" ${label.result===v?'selected':''}>${v}</option>`).join('')}
      </select>
      <label>notes</label><textarea id="notes_${r.run_id}">${esc(label.notes || '')}</textarea>
      <button onclick="saveLabel('${r.run_id}')">保存标注</button>
      <button onclick="openReplay('${r.run_id}')">回放</button>
      <button onclick="selectA('${r.run_id}')">设为 A</button>
      <button onclick="selectB('${r.run_id}')">设为 B</button>
      <button class="danger" onclick="deleteRun('${r.run_id}', '${esc(r.name)}')">删除</button>
      <div class="small">A: ${selectedA===r.run_id?'已选':'-'} B: ${selectedB===r.run_id?'已选':'-'}</div>
    `;
    root.appendChild(div);
  }
}
async function saveLabel(run){
  const data = {
    run,
    trial: document.getElementById('trial_'+run).value,
    kind: document.getElementById('kind_'+run).value,
    stage: document.getElementById('stage_'+run).value,
    result: document.getElementById('result_'+run).value,
    notes: document.getElementById('notes_'+run).value,
  };
  const r = await post('/api/annotate', data);
  if(!r.ok) alert(r.error);
  await loadRuns();
}
function selectA(run){ selectedA = run; render(); }
function selectB(run){ selectedB = run; render(); }
function openReplay(run){
  window.open(`/replay?run=${encodeURIComponent(run)}`, '_blank');
}
function openCompare(){
  if(!selectedA || !selectedB){ alert('先选 A 和 B'); return; }
  window.open(`/compare?a=${encodeURIComponent(selectedA)}&b=${encodeURIComponent(selectedB)}`, '_blank');
}
async function deleteRun(run, name){
  if(!confirm(`删除 ${name}?`)) return;
  const r = await post('/api/delete', {run});
  if(!r.ok) alert(r.error);
  await loadRuns();
}
document.getElementById('filterKind').addEventListener('change', render);
loadRuns();
</script>
</body>
</html>
"""


REPLAY_HTML = r"""<!doctype html>
<html lang="zh">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Franka VLA 单条回放</title>
  <style>
    body { margin:0; font-family:system-ui,sans-serif; background:#f6f7f9; color:#1f2933; }
    header { padding:14px 18px; background:#1f2933; color:white; display:flex; justify-content:space-between; }
    main { padding:14px; display:grid; grid-template-columns:minmax(360px, 560px) 1fr; gap:12px; }
    section { background:white; border:1px solid #d7dbe0; border-radius:6px; padding:12px; }
    img { width:100%; aspect-ratio:1; object-fit:contain; background:#e5e7eb; border-radius:4px; }
    input[type=range] { width:100%; }
    button { padding:8px 10px; border:1px solid #9aa3ad; background:#f8fafc; border-radius:4px; cursor:pointer; margin:4px 4px 0 0; }
    button.primary { background:#1f6feb; color:white; border-color:#1f6feb; }
    table { width:100%; border-collapse:collapse; font-size:12px; }
    td, th { border-bottom:1px solid #e5e7eb; padding:4px; text-align:right; }
    td:first-child, th:first-child { text-align:left; }
    .small { color:#667085; font-size:12px; word-break:break-all; }
    pre { background:#111820; color:#dbeafe; padding:10px; border-radius:4px; overflow:auto; max-height:420px; }
  </style>
</head>
<body>
<header><div>Franka VLA 单条回放</div><a style="color:white" href="/">返回</a></header>
<main>
  <section>
    <h3 id="name">loading</h3>
    <img id="img">
    <input id="slider" type="range" min="0" max="0" value="0" oninput="show(Number(this.value))">
    <div>
      <button onclick="prev()">上一帧</button>
      <button class="primary" onclick="togglePlay()" id="playBtn">播放</button>
      <button onclick="next()">下一帧</button>
    </div>
    <div class="small" id="meta"></div>
  </section>
  <section>
    <h3>当前帧参数</h3>
    <table id="table"></table>
    <h3>当前 Chunk</h3>
    <pre id="chunk"></pre>
  </section>
</main>
<script>
let replay = null;
let index = 0;
let timer = null;
function fmt(v){ return Array.isArray(v) ? '['+v.map(x=>Number(x).toFixed(4)).join(', ')+']' : String(v ?? ''); }
function currentChunk(step){
  return (replay.chunks || []).find(c => c.chunk_id === step.chunk_id) || null;
}
async function load(){
  const q = new URLSearchParams(window.location.search);
  const r = await fetch('/api/replay?run=' + encodeURIComponent(q.get('run') || ''));
  replay = await r.json();
  if(!replay.ok){ document.body.textContent = replay.error || 'load failed'; return; }
  document.getElementById('name').textContent = replay.run.name;
  document.getElementById('slider').max = Math.max(0, replay.steps.length - 1);
  show(0);
}
function show(i){
  if(!replay || !replay.steps.length) return;
  index = Math.max(0, Math.min(i, replay.steps.length - 1));
  document.getElementById('slider').value = index;
  const s = replay.steps[index];
  document.getElementById('img').src = s.policy_frame_url || s.camera_frame_url || '';
  document.getElementById('meta').textContent = `frame ${index}/${replay.steps.length-1}, step=${s.step}, chunk=${s.chunk_id}, action_index=${s.chunk_action_index}`;
  const rows = [
    ['timestamp', s.timestamp_utc],
    ['action_delta', fmt(s.action_delta)],
    ['velocity_command', fmt(s.velocity_command)],
    ['gripper_command', s.gripper_command],
    ['ee_xyz', s.proprio ? fmt(s.proprio.slice(7, 10)) : ''],
    ['gripper_width', s.proprio ? Number(s.proprio[14]).toFixed(5) : ''],
  ];
  document.getElementById('table').innerHTML = rows.map(r => `<tr><td>${r[0]}</td><td>${r[1]}</td></tr>`).join('');
  const c = currentChunk(s);
  document.getElementById('chunk').textContent = c ? JSON.stringify({
    chunk_id: c.chunk_id,
    start_step: c.start_step,
    summary: c.chunk_summary,
    processed_chunk: c.processed_chunk
  }, null, 2) : 'no chunk';
}
function next(){ show(index + 1); }
function prev(){ show(index - 1); }
function togglePlay(){
  if(timer){
    clearInterval(timer); timer = null;
    document.getElementById('playBtn').textContent = '播放';
    return;
  }
  document.getElementById('playBtn').textContent = '暂停';
  timer = setInterval(() => {
    if(!replay || index >= replay.steps.length - 1){ togglePlay(); return; }
    next();
  }, 180);
}
window.addEventListener('keydown', e => {
  if(e.key === 'ArrowLeft') prev();
  if(e.key === 'ArrowRight') next();
  if(e.key === ' ') { e.preventDefault(); togglePlay(); }
});
load();
</script>
</body>
</html>
"""


COMPARE_HTML = r"""<!doctype html>
<html lang="zh">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Franka VLA 对比</title>
  <style>
    body { margin:0; font-family:system-ui,sans-serif; background:#f6f7f9; color:#1f2933; }
    header { padding:14px 18px; background:#1f2933; color:white; display:flex; justify-content:space-between; }
    main { padding:14px; display:grid; grid-template-columns:1fr 1fr; gap:12px; }
    section { background:white; border:1px solid #d7dbe0; border-radius:6px; padding:12px; }
    img { width:100%; aspect-ratio:1; object-fit:contain; background:#e5e7eb; border-radius:4px; }
    input[type=range] { width:100%; grid-column:1/-1; }
    table { width:100%; border-collapse:collapse; font-size:12px; }
    td, th { border-bottom:1px solid #e5e7eb; padding:4px; text-align:right; }
    td:first-child, th:first-child { text-align:left; }
    .small { color:#667085; font-size:12px; word-break:break-all; }
    pre { background:#111820; color:#dbeafe; padding:10px; border-radius:4px; overflow:auto; max-height:360px; }
  </style>
</head>
<body>
<header><div>Franka VLA 逐帧对比</div><a style="color:white" href="/">返回</a></header>
<main>
  <input id="slider" type="range" min="0" max="0" value="0" oninput="show(Number(this.value))">
  <section style="grid-column:1/-1">
    <button onclick="prev()">上一帧</button>
    <button onclick="togglePlay()" id="playBtn">播放</button>
    <button onclick="next()">下一帧</button>
  </section>
  <section>
    <h3>A <span id="aName" class="small"></span></h3>
    <img id="aImg">
    <pre id="aInfo"></pre>
  </section>
  <section>
    <h3>B <span id="bName" class="small"></span></h3>
    <img id="bImg">
    <pre id="bInfo"></pre>
  </section>
  <section style="grid-column:1/-1">
    <h3>差异</h3>
    <div id="summary" class="small"></div>
    <table id="diff"></table>
  </section>
</main>
<script>
let data = null;
let index = 0;
let timer = null;
function fmt(v){ return Array.isArray(v) ? '['+v.map(x=>Number(x).toFixed(4)).join(', ')+']' : String(v ?? ''); }
async function load(){
  const q = new URLSearchParams(window.location.search);
  const r = await fetch(`/api/compare?a=${encodeURIComponent(q.get('a')||'')}&b=${encodeURIComponent(q.get('b')||'')}`);
  data = await r.json();
  if(!data.ok){ document.body.textContent = data.error || 'compare failed'; return; }
  document.getElementById('aName').textContent = data.a.name;
  document.getElementById('bName').textContent = data.b.name;
  document.getElementById('slider').max = Math.max(0, data.rows.length - 1);
  document.getElementById('summary').textContent =
    `n=${data.n}, mean_action_l1=${data.summary.mean_action_l1.toFixed(5)}, mean_ee_l2=${data.summary.mean_ee_l2.toFixed(5)} m`;
  show(0);
}
function show(i){
  if(!data || !data.rows.length) return;
  index = Math.max(0, Math.min(i, data.rows.length - 1));
  document.getElementById('slider').value = index;
  const r = data.rows[index];
  document.getElementById('aImg').src = r.a_frame || '';
  document.getElementById('bImg').src = r.b_frame || '';
  document.getElementById('aInfo').textContent = JSON.stringify({
    step:r.a_step, action:r.a_action, gripper:r.a_gripper, ee:r.a_ee
  }, null, 2);
  document.getElementById('bInfo').textContent = JSON.stringify({
    step:r.b_step, action:r.b_action, gripper:r.b_gripper, ee:r.b_ee
  }, null, 2);
  const rows = [
    ['index', r.i],
    ['action_l1', r.action_l1?.toFixed(6)],
    ['ee_l2_m', r.ee_l2 == null ? '' : r.ee_l2.toFixed(6)],
    ['A action', fmt(r.a_action)],
    ['B action', fmt(r.b_action)],
    ['A gripper', r.a_gripper],
    ['B gripper', r.b_gripper],
    ['A ee', fmt(r.a_ee)],
    ['B ee', fmt(r.b_ee)],
  ];
  document.getElementById('diff').innerHTML = rows.map(x=>`<tr><td>${x[0]}</td><td>${x[1]}</td></tr>`).join('');
}
function next(){ show(index + 1); }
function prev(){ show(index - 1); }
function togglePlay(){
  if(timer){
    clearInterval(timer); timer = null;
    document.getElementById('playBtn').textContent = '播放';
    return;
  }
  document.getElementById('playBtn').textContent = '暂停';
  timer = setInterval(() => {
    if(!data || index >= data.rows.length - 1){ togglePlay(); return; }
    next();
  }, 180);
}
window.addEventListener('keydown', e => {
  if(e.key === 'ArrowLeft') prev();
  if(e.key === 'ArrowRight') next();
  if(e.key === ' ') { e.preventDefault(); togglePlay(); }
});
load();
</script>
</body>
</html>
"""


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8090)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    TEST_ROOT.mkdir(parents=True, exist_ok=True)
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Franka VLA diagnostic collector: http://{args.host}:{args.port}")
    print("Scanning:", ", ".join(str(p) for p in SCAN_ROOTS))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
