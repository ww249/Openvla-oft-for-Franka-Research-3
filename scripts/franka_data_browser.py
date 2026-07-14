#!/usr/bin/env python3
import argparse
import json
import os
import shutil
import subprocess
import sys
import threading
import time
import urllib.parse
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import yaml


HTML = r"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Franka 数据回放</title>
  <style>
    :root {
      color-scheme: light;
      --bg: #f6f7f9;
      --panel: #ffffff;
      --text: #1c2024;
      --muted: #68707d;
      --line: #d8dde6;
      --accent: #0f766e;
      --bad: #b42318;
      --ok: #067647;
      --warn: #b54708;
      font-family: Inter, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    }
    body { margin: 0; background: var(--bg); color: var(--text); }
    header { height: 48px; display: flex; align-items: center; gap: 12px; padding: 0 18px; border-bottom: 1px solid var(--line); background: var(--panel); }
    header h1 { font-size: 17px; margin: 0; font-weight: 650; }
    header button, .button { border: 1px solid var(--line); background: #fff; color: var(--text); height: 30px; padding: 0 10px; border-radius: 6px; cursor: pointer; }
    header button.primary, .button.primary { background: var(--accent); color: #fff; border-color: var(--accent); }
    header button.danger, .button.danger { background: var(--bad); color: #fff; border-color: var(--bad); }
    main { display: grid; grid-template-columns: 330px minmax(0, 1fr); min-height: calc(100vh - 49px); }
    aside { border-right: 1px solid var(--line); background: var(--panel); overflow: auto; }
    .filters { padding: 12px; display: flex; gap: 8px; border-bottom: 1px solid var(--line); }
    .filters input { flex: 1; height: 30px; border: 1px solid var(--line); border-radius: 6px; padding: 0 8px; }
    .summary { padding: 10px 12px; display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; border-bottom: 1px solid var(--line); background: #fbfcfd; }
    .summary .item { border: 1px solid var(--line); border-radius: 6px; background: #fff; padding: 7px; }
    .summary .label { color: var(--muted); font-size: 11px; }
    .summary .value { margin-top: 2px; font-size: 18px; font-weight: 700; }
    .episode { padding: 10px 12px; border-bottom: 1px solid var(--line); cursor: pointer; }
    .episode:hover { background: #f2f5f7; }
    .episode.active { background: #e7f3f1; border-left: 4px solid var(--accent); padding-left: 8px; }
    .episode .id { font-size: 13px; font-weight: 650; word-break: break-all; }
    .episode .meta { margin-top: 5px; display: flex; flex-wrap: wrap; gap: 6px; color: var(--muted); font-size: 12px; }
    .tag { display: inline-flex; align-items: center; height: 20px; padding: 0 7px; border-radius: 999px; border: 1px solid var(--line); background: #fff; font-size: 12px; }
    .tag.ok { color: var(--ok); border-color: #a6d8bd; background: #ecfdf3; }
    .tag.bad { color: var(--bad); border-color: #f4b8b0; background: #fef3f2; }
    .tag.warn { color: var(--warn); border-color: #f7c98b; background: #fffaeb; }
    section { padding: 16px; overflow: auto; }
    .grid { display: grid; grid-template-columns: repeat(4, minmax(120px, 1fr)); gap: 10px; }
    .stat { background: var(--panel); border: 1px solid var(--line); border-radius: 8px; padding: 10px; }
    .stat .label { color: var(--muted); font-size: 12px; }
    .stat .value { margin-top: 4px; font-size: 20px; font-weight: 700; }
    .layout { display: grid; grid-template-columns: minmax(0, 1.2fr) minmax(340px, 0.8fr); gap: 14px; margin-top: 14px; }
    .panel { background: var(--panel); border: 1px solid var(--line); border-radius: 8px; overflow: hidden; }
    .panel h2 { font-size: 14px; margin: 0; padding: 10px 12px; border-bottom: 1px solid var(--line); }
    .panel .body { padding: 12px; }
    .viewer img, .viewer video { width: 100%; max-height: 62vh; object-fit: contain; background: #111; border-radius: 6px; }
    .controls { display: flex; align-items: center; gap: 8px; margin-top: 10px; }
    input[type=range] { flex: 1; }
    table { width: 100%; border-collapse: collapse; font-size: 13px; }
    th, td { text-align: left; padding: 7px 6px; border-bottom: 1px solid var(--line); vertical-align: top; }
    th { color: var(--muted); font-weight: 600; }
    pre { margin: 0; white-space: pre-wrap; word-break: break-word; font-size: 12px; line-height: 1.45; background: #f8fafc; border: 1px solid var(--line); border-radius: 6px; padding: 10px; max-height: 420px; overflow: auto; }
    .tabs { display: flex; border-bottom: 1px solid var(--line); background: #fbfcfd; }
    .tabs button { flex: 1; height: 34px; border: 0; border-right: 1px solid var(--line); background: transparent; cursor: pointer; }
    .tabs button.active { background: #fff; color: var(--accent); font-weight: 650; }
    .hidden { display: none; }
    .notice { color: var(--muted); font-size: 13px; line-height: 1.5; }
    .row { display: flex; gap: 8px; flex-wrap: wrap; align-items: center; }
    @media (max-width: 980px) {
      main { grid-template-columns: 1fr; }
      aside { max-height: 38vh; border-right: 0; border-bottom: 1px solid var(--line); }
      .layout { grid-template-columns: 1fr; }
      .grid { grid-template-columns: repeat(2, minmax(120px, 1fr)); }
    }
  </style>
</head>
<body>
  <header>
    <h1>Franka 数据回放</h1>
    <button onclick="loadEpisodes()">刷新</button>
    <button class="primary" onclick="convertSelected()">转换当前</button>
    <button onclick="validateSelected()">校验当前</button>
    <button onclick="makeVideo()">生成视频</button>
    <button onclick="exportRlds()">导出RLDS</button>
    <button class="danger" onclick="deleteSelected()">删除当前</button>
    <span id="status" class="notice"></span>
  </header>
  <main>
    <aside>
      <div class="filters">
        <input id="search" placeholder="搜索 episode / success" oninput="renderEpisodes()">
      </div>
      <div id="episodeSummary" class="summary"></div>
      <div id="filterSummary" class="notice" style="padding:8px 12px;border-bottom:1px solid var(--line);"></div>
      <div id="episodes"></div>
    </aside>
    <section>
      <div id="empty" class="notice">选择左侧 episode 查看数据。</div>
      <div id="detail" class="hidden">
        <div class="row">
          <h2 id="title" style="margin:0;font-size:18px;"></h2>
          <span id="successTag" class="tag"></span>
          <span id="convertedTag" class="tag"></span>
        </div>
        <div class="grid" id="stats"></div>
        <div class="layout">
          <div class="panel">
            <h2>RLDS Resize 图像 / 视频</h2>
            <div class="body viewer">
              <div id="imageBox">
                <img id="frame" alt="frame">
                <div class="controls">
                  <button onclick="togglePlay()" id="playBtn">播放</button>
                  <input id="slider" type="range" min="0" value="0" oninput="showFrame(Number(this.value))">
                  <span id="frameLabel" class="notice"></span>
                </div>
              </div>
              <div id="videoBox" class="hidden">
                <video id="video" controls loop></video>
              </div>
              <div class="controls">
                <button onclick="showImages()">图片序列</button>
                <button onclick="showVideo()">预览视频</button>
              </div>
              <p id="viewerNotice" class="notice"></p>
            </div>
          </div>
          <div class="panel">
            <div class="tabs">
              <button class="active" onclick="tab('topics')">Topic</button>
              <button onclick="tab('step')">Step</button>
              <button onclick="tab('validation')">校验</button>
              <button onclick="tab('meta')">Metadata</button>
              <button onclick="tab('logs')">日志</button>
            </div>
            <div class="body">
              <div id="tab-topics"></div>
              <div id="tab-step" class="hidden"></div>
              <div id="tab-validation" class="hidden"></div>
              <div id="tab-meta" class="hidden"><pre id="metaPre"></pre></div>
              <div id="tab-logs" class="hidden"><pre id="logPre"></pre></div>
            </div>
          </div>
        </div>
      </div>
    </section>
  </main>
<script>
let episodes = [];
let current = null;
let detail = null;
let timer = null;

function setStatus(text) { document.getElementById('status').textContent = text || ''; }
async function api(path, opts) {
  const res = await fetch(path, opts);
  const data = await res.json();
  if (!res.ok) throw new Error(data.error || res.statusText);
  return data;
}
function fmt(n, digits=1) {
  if (n === null || n === undefined || Number.isNaN(Number(n))) return '-';
  return Number(n).toFixed(digits);
}
function humanBytes(n) {
  if (!n) return '0 B';
  const units = ['B','KiB','MiB','GiB','TiB'];
  let v = Number(n), i = 0;
  while (v >= 1024 && i < units.length - 1) { v /= 1024; i++; }
  return `${v.toFixed(i ? 1 : 0)} ${units[i]}`;
}
async function loadEpisodes() {
  setStatus('读取 episode...');
  episodes = (await api('/api/episodes')).episodes;
  renderEpisodes();
  setStatus(summaryText());
}
function summaryText() {
  const ok = episodes.filter(ep => ep.success === true).length;
  const bad = episodes.filter(ep => ep.success === false).length;
  const unknown = episodes.length - ok - bad;
  const totalDuration = episodes.reduce((sum, ep) => sum + Number(ep.duration_s || 0), 0);
  const totalSize = episodes.reduce((sum, ep) => sum + Number(ep.size_bytes || 0), 0);
  const converted = episodes.filter(ep => ep.converted).length;
  const totalSteps = episodes.reduce((sum, ep) => sum + Number(ep.converted_steps || 0), 0);
  return `共 ${episodes.length} 条，成功 ${ok}，失败 ${bad}，未知 ${unknown}，raw ${fmt(totalDuration, 1)}s / ${humanBytes(totalSize)}，已转换 ${converted} 条 / ${totalSteps} steps`;
}
function renderEpisodeSummary() {
  const ok = episodes.filter(ep => ep.success === true).length;
  const bad = episodes.filter(ep => ep.success === false).length;
  const unknown = episodes.length - ok - bad;
  const totalDuration = episodes.reduce((sum, ep) => sum + Number(ep.duration_s || 0), 0);
  const totalSize = episodes.reduce((sum, ep) => sum + Number(ep.size_bytes || 0), 0);
  const totalImages = episodes.reduce((sum, ep) => sum + Number(ep.image_count || 0), 0);
  const converted = episodes.filter(ep => ep.converted).length;
  const totalSteps = episodes.reduce((sum, ep) => sum + Number(ep.converted_steps || 0), 0);
  document.getElementById('episodeSummary').innerHTML = `
    <div class="item"><div class="label">总数</div><div class="value">${episodes.length}</div></div>
    <div class="item"><div class="label">成功</div><div class="value" style="color:var(--ok)">${ok}</div></div>
    <div class="item"><div class="label">失败</div><div class="value" style="color:${bad ? 'var(--bad)' : 'var(--muted)'}">${bad}</div></div>
    <div class="item"><div class="label">未知</div><div class="value" style="color:var(--muted)">${unknown}</div></div>
    <div class="item"><div class="label">Raw时长</div><div class="value">${fmt(totalDuration, 0)}s</div></div>
    <div class="item"><div class="label">Raw大小</div><div class="value">${humanBytes(totalSize)}</div></div>
    <div class="item"><div class="label">图像帧</div><div class="value">${totalImages}</div></div>
    <div class="item"><div class="label">转换/Steps</div><div class="value">${converted}/${totalSteps}</div></div>`;
}
function renderEpisodes() {
  renderEpisodeSummary();
  const q = document.getElementById('search').value.toLowerCase();
  const box = document.getElementById('episodes');
  box.innerHTML = '';
  let visible = 0;
  for (const ep of episodes) {
    const text = `${ep.sequence || ''} ${ep.id} ${ep.success} ${ep.task || ''} ${ep.source || ''}`.toLowerCase();
    if (q && !text.includes(q)) continue;
    visible++;
    const div = document.createElement('div');
    div.className = 'episode' + (current === ep.id ? ' active' : '');
    div.onclick = () => loadDetail(ep.id);
    div.innerHTML = `
      <div class="id">#${ep.sequence || '-'} ${ep.id}</div>
      <div class="meta">
        <span class="tag ${ep.success === true ? 'ok' : ep.success === false ? 'bad' : 'warn'}">${ep.success === true ? '成功' : ep.success === false ? '失败' : '未知'}</span>
        <span class="tag ${ep.valid ? 'ok' : 'bad'}">${ep.valid ? 'bag有效' : '无metadata'}</span>
        <span class="tag ${ep.converted ? 'ok' : 'warn'}">${ep.converted ? '已转换' : '未转换'}</span>
        <span class="tag">${ep.source === 'external' ? '移动硬盘' : '本地'}</span>
        <span>${fmt(ep.duration_s, 1)}s</span>
        <span>${humanBytes(ep.size_bytes)}</span>
      </div>`;
    box.appendChild(div);
  }
  document.getElementById('filterSummary').textContent =
    q ? `当前筛选显示 ${visible} / ${episodes.length} 条` : `当前显示全部 ${episodes.length} 条，编号按时间从早到晚排列`;
}
async function loadDetail(id) {
  current = id;
  renderEpisodes();
  setStatus('读取详情...');
  resetMediaViewer();
  detail = await api('/api/episode?id=' + encodeURIComponent(id));
  document.getElementById('empty').classList.add('hidden');
  document.getElementById('detail').classList.remove('hidden');
  renderDetail();
  setStatus('');
}
function stat(label, value) {
  return `<div class="stat"><div class="label">${label}</div><div class="value">${value}</div></div>`;
}
function resetMediaViewer() {
  if (timer) {
    clearInterval(timer);
    timer = null;
  }
  document.getElementById('playBtn').textContent = '播放';
  document.getElementById('imageBox').classList.remove('hidden');
  document.getElementById('videoBox').classList.add('hidden');
  const video = document.getElementById('video');
  video.pause();
  video.removeAttribute('src');
  video.load();
}
function renderDetail() {
  const ep = detail.episode;
  document.getElementById('title').textContent = `#${ep.sequence || '-'} ${ep.id}`;
  const success = document.getElementById('successTag');
  success.className = 'tag ' + (ep.success === true ? 'ok' : ep.success === false ? 'bad' : 'warn');
  success.textContent = ep.success === true ? '成功' : ep.success === false ? '失败' : '未知';
  const converted = document.getElementById('convertedTag');
  converted.className = 'tag ' + (detail.converted ? 'ok' : 'warn');
  converted.textContent = detail.converted ? '已转换' : '未转换';
  const conv = detail.converted_summary || {};
  document.getElementById('stats').innerHTML =
    stat('编号', `#${ep.sequence || '-'}`) +
    stat('Raw时长', `${fmt(ep.duration_s, 1)}s`) +
    stat('Raw大小', humanBytes(ep.size_bytes)) +
    stat('图像帧', ep.image_count || '-') +
    stat('OpenVLA Steps', conv.steps || '-') +
    stat('RLDS图像', conv.image_size || '-') +
    stat('Resize策略', conv.image_resize || '-') +
    stat('Action维度', conv.action_len || '-') +
    stat('Proprio维度', conv.proprio_len || '-') +
    stat('Chunk配置', conv.action_chunk_size || '-') +
    stat('No-op裁剪', conv.noop_trim ? `${conv.noop_trim.start_steps || 0}/${conv.noop_trim.end_steps || 0}` : '-') +
    stat('缺Action', conv.missing_action ?? '-') +
    stat('缺Proprio', conv.missing_proprio ?? '-');
  renderTopics();
  renderValidation();
  renderStep(0);
  document.getElementById('metaPre').textContent = JSON.stringify(detail.metadata, null, 2);
  document.getElementById('logPre').textContent = detail.rosbag_log || '无日志';
  setupViewer();
}
function renderTopics() {
  const topics = detail.topics || {};
  let html = '<table><thead><tr><th>Topic</th><th>Count</th><th>Hz</th><th>Type</th></tr></thead><tbody>';
  for (const [name, t] of Object.entries(topics).sort()) {
    const hz = detail.episode.duration_s ? (t.count / detail.episode.duration_s) : 0;
    html += `<tr><td>${name}</td><td>${t.count}</td><td>${fmt(hz, 1)}</td><td>${t.type || ''}</td></tr>`;
  }
  html += '</tbody></table>';
  document.getElementById('tab-topics').innerHTML = html;
}
function renderStep(i) {
  if (!detail.frames || !detail.frames.length) {
    document.getElementById('tab-step').innerHTML = '<p class="notice">未转换，暂无 step 数据。</p>';
    return;
  }
  const row = detail.frames[Math.max(0, Math.min(i, detail.frames.length - 1))];
  document.getElementById('tab-step').innerHTML = `<pre>${JSON.stringify(row, null, 2)}</pre>`;
}
function setupViewer() {
  resetMediaViewer();
  const slider = document.getElementById('slider');
  if (!detail.frames || !detail.frames.length) {
    document.getElementById('viewerNotice').textContent = '该 episode 还没有转换。点击“转换当前”后可查看图片序列。';
    document.getElementById('frame').removeAttribute('src');
    slider.max = 0;
    document.getElementById('frameLabel').textContent = '0 / 0';
    return;
  }
  const conv = detail.converted_summary || {};
  const resizeText = conv.image_size ? `RLDS resize结果：${conv.image_size}，${conv.image_resize || 'unknown'}` : '';
  document.getElementById('viewerNotice').textContent = resizeText;
  slider.max = detail.frames.length - 1;
  showFrame(0);
}
function showFrame(i) {
  if (!detail || !detail.frames || !detail.frames.length) return;
  i = Math.max(0, Math.min(i, detail.frames.length - 1));
  const row = detail.frames[i];
  document.getElementById('slider').value = i;
  document.getElementById('frame').src = '/media?path=' + encodeURIComponent(row.image_abs);
  document.getElementById('frameLabel').textContent = `${i + 1} / ${detail.frames.length}`;
  renderStep(i);
}
function togglePlay() {
  if (!detail || !detail.frames || !detail.frames.length) return;
  const btn = document.getElementById('playBtn');
  if (timer) {
    clearInterval(timer); timer = null; btn.textContent = '播放'; return;
  }
  btn.textContent = '暂停';
  timer = setInterval(() => {
    const slider = document.getElementById('slider');
    let next = Number(slider.value) + 1;
    if (next >= detail.frames.length) next = 0;
    showFrame(next);
  }, 1000 / 10);
}
function showImages() {
  const video = document.getElementById('video');
  video.pause();
  document.getElementById('imageBox').classList.remove('hidden');
  document.getElementById('videoBox').classList.add('hidden');
}
function showVideo() {
  if (!detail || !detail.video_abs) {
    setStatus('还没有预览视频，先点击“生成视频”。');
    return;
  }
  const video = document.getElementById('video');
  video.pause();
  video.src = '/media?path=' + encodeURIComponent(detail.video_abs) + '&t=' + Date.now();
  video.load();
  document.getElementById('imageBox').classList.add('hidden');
  document.getElementById('videoBox').classList.remove('hidden');
}
function tab(name) {
  for (const b of document.querySelectorAll('.tabs button')) b.classList.remove('active');
  for (const id of ['topics','step','validation','meta','logs']) document.getElementById('tab-' + id).classList.add('hidden');
  const buttons = Array.from(document.querySelectorAll('.tabs button'));
  const idx = ['topics','step','validation','meta','logs'].indexOf(name);
  if (buttons[idx]) buttons[idx].classList.add('active');
  document.getElementById('tab-' + name).classList.remove('hidden');
}
function renderValidation() {
  const checks = (detail.validation && detail.validation.checks) || [];
  if (!checks.length) {
    document.getElementById('tab-validation').innerHTML = '<p class="notice">暂无校验结果。</p>';
    return;
  }
  let html = '<table><thead><tr><th>状态</th><th>项目</th><th>说明</th></tr></thead><tbody>';
  for (const check of checks) {
    const klass = check.status === 'ok' ? 'ok' : check.status === 'warn' ? 'warn' : 'bad';
    const label = check.status === 'ok' ? '通过' : check.status === 'warn' ? '警告' : '失败';
    html += `<tr><td><span class="tag ${klass}">${label}</span></td><td>${check.name}</td><td>${check.message}</td></tr>`;
  }
  html += '</tbody></table>';
  document.getElementById('tab-validation').innerHTML = html;
}
async function convertSelected() {
  if (!current) return;
  setStatus('转换中，可能需要几十秒...');
  await api('/api/convert', {method:'POST', body: JSON.stringify({id: current})});
  await loadEpisodes();
  await loadDetail(current);
  setStatus('转换完成');
}
async function validateSelected() {
  if (!current) return;
  setStatus('校验中...');
  await loadDetail(current);
  tab('validation');
  setStatus('校验完成');
}
async function makeVideo() {
  if (!current) return;
  setStatus('生成视频中...');
  await api('/api/make_video', {method:'POST', body: JSON.stringify({id: current})});
  await loadDetail(current);
  showVideo();
  setStatus('视频已生成');
}
async function exportRlds() {
  setStatus('导出 RLDS builder 中...');
  const result = await api('/api/export_rlds', {method:'POST', body: JSON.stringify({})});
  setStatus(`RLDS builder 已生成: ${result.dataset_name}, episodes=${result.num_episodes}`);
}
async function deleteSelected() {
  if (!current) return;
  const message = `确认删除 ${current}？\\n\\n会删除 raw bag、rosbag日志、转换结果和 episodes.jsonl 中的记录。`;
  if (!confirm(message)) return;
  setStatus('删除中...');
  await api('/api/delete', {method:'POST', body: JSON.stringify({id: current})});
  current = null;
  detail = null;
  document.getElementById('detail').classList.add('hidden');
  document.getElementById('empty').classList.remove('hidden');
  await loadEpisodes();
  setStatus('已删除');
}
loadEpisodes();
</script>
</body>
</html>
"""


class BrowserState:
    def __init__(self, root: Path, host: str, port: int):
        self.root = root.resolve()
        self.rosbags = self.root / "datasets" / "rosbags"
        self.openvla = self.root / "datasets" / "openvla_intermediate"
        self.external_root = Path("/media/ww/WIN_DATA/Datasets/openvla-for-franka3")
        self.rosbag_roots = unique_existing_dirs(
            [
                self.rosbags,
                self.external_root / "rosbags",
            ]
        )
        self.openvla_roots = unique_existing_dirs(
            [
                self.external_root / "openvla_intermediate",
                self.openvla,
                self.root / "datasets" / "openvla_intermediate_no_noops_unsplit",
            ]
        )
        self.host = host
        self.port = port


def unique_existing_dirs(paths: list[Path]) -> list[Path]:
    result = []
    seen = set()
    for path in paths:
        try:
            resolved = path.expanduser().resolve()
        except OSError:
            continue
        if resolved in seen or not resolved.exists() or not resolved.is_dir():
            continue
        seen.add(resolved)
        result.append(resolved)
    return result


def read_json(path: Path, default: Any = None) -> Any:
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return default


def read_yaml(path: Path) -> Any:
    try:
        return yaml.safe_load(path.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError):
        return None


def episode_sort_key(path: Path) -> tuple[str, float]:
    parts = path.name.split("_")
    if len(parts) >= 2 and parts[0].isdigit() and parts[1].isdigit():
        return (parts[0] + parts[1], path.stat().st_mtime)
    return ("99999999999999", path.stat().st_mtime)


def openvla_dir_for_episode(state: BrowserState, episode_id: str) -> Path:
    for root in state.openvla_roots:
        candidate = root / episode_id
        if candidate.exists():
            return candidate
    return state.openvla / episode_id


def bag_dir_for_episode(state: BrowserState, episode_id: str) -> Path:
    for root in state.rosbag_roots:
        candidate = root / episode_id
        if candidate.exists():
            return candidate
    return state.rosbags / episode_id


def human_episode_summary(state: BrowserState, bag_dir: Path, sequence: int | None = None) -> dict[str, Any]:
    episode_id = bag_dir.name
    metadata = read_json(bag_dir / "metadata.json", {}) or {}
    info = read_yaml(bag_dir / "metadata.yaml")
    bag_info = (info or {}).get("rosbag2_bagfile_information", {})
    duration_s = float(bag_info.get("duration", {}).get("nanoseconds", 0)) / 1e9
    topics = topic_summary(bag_dir)
    size_bytes = sum(path.stat().st_size for path in bag_dir.rglob("*") if path.is_file())
    openvla_dir = openvla_dir_for_episode(state, episode_id)
    converted = (openvla_dir / "data.jsonl").exists()
    converted_info = converted_summary(openvla_dir) if converted else None
    success = metadata.get("success")
    if success is None:
        success = ((metadata.get("summary") or {}).get("manifest") or {}).get("success")
    return {
        "sequence": sequence,
        "id": episode_id,
        "task": metadata.get("instruction") or metadata.get("task_name") or "",
        "success": success,
        "valid": (bag_dir / "metadata.yaml").exists(),
        "converted": converted,
        "converted_steps": int((converted_info or {}).get("steps") or 0),
        "duration_s": duration_s,
        "size_bytes": size_bytes,
        "image_count": int((topics.get("/camera/image_raw") or {}).get("count", 0)),
        "bag_path": str(bag_dir),
        "converted_path": str(openvla_dir) if converted else "",
        "source": "external" if state.external_root in bag_dir.resolve().parents else "local",
    }


def topic_summary(bag_dir: Path) -> dict[str, dict[str, Any]]:
    info = read_yaml(bag_dir / "metadata.yaml")
    bag_info = (info or {}).get("rosbag2_bagfile_information", {})
    topics = {}
    for item in bag_info.get("topics_with_message_count", []):
        meta = item.get("topic_metadata", {})
        name = meta.get("name")
        if name:
            topics[name] = {
                "type": meta.get("type", ""),
                "count": int(item.get("message_count", 0)),
            }
    return topics


def episode_dirs(state: BrowserState) -> list[Path]:
    by_id: dict[str, Path] = {}
    for root in state.rosbag_roots:
        if not root.exists():
            continue
        for path in root.iterdir():
            if path.is_dir() and path.name.startswith("20"):
                by_id.setdefault(path.name, path)
    return sorted(by_id.values(), key=episode_sort_key)


def converted_rows(openvla_dir: Path, limit: int = 5000) -> list[dict[str, Any]]:
    data_path = openvla_dir / "data.jsonl"
    if not data_path.exists():
        return []
    rows = []
    try:
        with data_path.open("r", encoding="utf-8") as stream:
            for index, line in enumerate(stream):
                if index >= limit:
                    break
                if line.strip():
                    rows.append(json.loads(line))
    except (OSError, json.JSONDecodeError):
        return []
    return rows


def converted_summary(openvla_dir: Path) -> dict[str, Any] | None:
    rows = converted_rows(openvla_dir, limit=1_000_000)
    meta = read_json(openvla_dir / "metadata.json", {}) or {}
    if not rows and not meta:
        return None
    first = rows[0] if rows else {}
    skipped = meta.get("skipped") or {}
    return {
        "steps": len(rows),
        "image_size": "x".join(str(value) for value in meta.get("image_size", [])),
        "image_resize": meta.get("image_resize", ""),
        "action_len": len(first.get("action", [])),
        "proprio_len": len(first.get("proprio", [])),
        "action_chunk_size": int(meta.get("action_chunk_size") or 0),
        "noop_trim": meta.get("noop_trim") or {},
        "missing_action": skipped.get("missing_action", 0),
        "missing_proprio": skipped.get("missing_proprio", 0),
    }


def validation_summary(state: BrowserState, episode_id: str) -> dict[str, Any]:
    bag_dir = bag_dir_for_episode(state, episode_id)
    openvla_dir = openvla_dir_for_episode(state, episode_id)
    topics = topic_summary(bag_dir)
    summary = human_episode_summary(state, bag_dir)
    converted = converted_summary(openvla_dir)
    checks = []

    def add(status: str, name: str, message: str) -> None:
        checks.append({"status": status, "name": name, "message": message})

    required_topics = [
        "/camera/image_raw",
        "/camera/camera_info",
        "/joint_states",
        "/teleop/action_json",
        "/franka/ee_pose_json",
        "/franka/proprio_json",
        "/franka/robot_state_json",
        "/franka/gripper_state_json",
    ]
    missing = [topic for topic in required_topics if int((topics.get(topic) or {}).get("count", 0)) == 0]
    add("ok" if not missing else "bad", "必录 topic", "全部存在" if not missing else "缺少: " + ", ".join(missing))

    duration = float(summary.get("duration_s") or 0.0)
    image_count = int((topics.get("/camera/image_raw") or {}).get("count", 0))
    action_count = int((topics.get("/teleop/action_json") or {}).get("count", 0))
    proprio_count = int((topics.get("/franka/proprio_json") or {}).get("count", 0))
    image_hz = image_count / duration if duration > 0.0 else 0.0
    action_hz = action_count / duration if duration > 0.0 else 0.0
    proprio_hz = proprio_count / duration if duration > 0.0 else 0.0
    add("ok" if 24.0 <= image_hz <= 33.0 else "warn", "Raw相机频率", f"{image_hz:.2f} Hz，目标 30 Hz")
    add("ok" if 8.0 <= action_hz <= 12.0 else "warn", "Raw Action频率", f"{action_hz:.2f} Hz，目标 10 Hz")
    add("ok" if 80.0 <= proprio_hz <= 120.0 else "warn", "Raw Proprio频率", f"{proprio_hz:.2f} Hz，目标 100 Hz")

    if converted is None:
        add("warn", "OpenVLA转换", "尚未转换，点击“转换当前”后可检查 step/action/proprio/no-op裁剪")
    else:
        steps = int(converted.get("steps") or 0)
        action_len = int(converted.get("action_len") or 0)
        proprio_len = int(converted.get("proprio_len") or 0)
        chunk_size = int(converted.get("action_chunk_size") or 0)
        missing_action = int(converted.get("missing_action") or 0)
        missing_proprio = int(converted.get("missing_proprio") or 0)
        metadata = read_json(openvla_dir / "metadata.json", {}) or {}
        target_hz = float(metadata.get("target_hz") or 0.0)
        image_size = metadata.get("image_size") or []
        image_resize = metadata.get("image_resize") or ""
        missing_ratio = missing_action / max(image_count, 1)
        add("ok" if steps > 0 else "bad", "Step数量", f"{steps} steps")
        add("ok" if image_size == [224, 224] else "bad", "RLDS图像尺寸", f"{image_size or '-'}，期望 [224, 224]")
        add(
            "ok" if image_resize == "openvla-oft" else "warn",
            "Resize策略",
            f"{image_resize or '-'}，期望 openvla-oft",
        )
        add("ok" if action_len == 7 else "bad", "Action维度", f"{action_len}，期望 7")
        add("ok" if proprio_len == 15 else "bad", "Proprio维度", f"{proprio_len}，期望 15")
        add("ok" if chunk_size == 16 else "bad", "Action chunk配置", f"{chunk_size}，期望 16，由OpenVLA-OFT dataloader构造")
        add("ok" if abs(target_hz - 10.0) <= 0.1 else "warn", "OpenVLA目标频率", f"{target_hz:.2f} Hz，期望 10 Hz")
        add("ok" if missing_ratio <= 0.02 else "warn", "缺失Action", f"{missing_action} 帧，占图像 {missing_ratio * 100:.2f}%")
        add("ok" if missing_proprio == 0 else "warn", "缺失Proprio", f"{missing_proprio} 帧")
        trim = converted.get("noop_trim") or {}
        add(
            "ok",
            "首尾no-op裁剪",
            f"开头 {trim.get('start_steps', 0)} 帧 / {trim.get('start_sec', 0)} s，结尾 {trim.get('end_steps', 0)} 帧 / {trim.get('end_sec', 0)} s",
        )

    rank = {"ok": 0, "warn": 1, "bad": 2}
    overall = max(checks, key=lambda item: rank[item["status"]])["status"] if checks else "warn"
    return {"overall": overall, "checks": checks}


def frame_rows(openvla_dir: Path) -> list[dict[str, Any]]:
    rows = converted_rows(openvla_dir, limit=20000)
    frames = []
    for row in rows:
        image_path = openvla_dir / str(row.get("image_path", ""))
        item = dict(row)
        item["image_abs"] = str(image_path.resolve())
        frames.append(item)
    return frames


def safe_path(state: BrowserState, raw: str) -> Path:
    path = Path(raw).expanduser().resolve()
    allowed = [state.root.resolve(), Path("/tmp").resolve()]
    allowed.extend(state.rosbag_roots)
    allowed.extend(state.openvla_roots)
    if not any(path == base or base in path.parents for base in allowed):
        raise ValueError("path outside allowed roots")
    if not path.exists() or not path.is_file():
        raise FileNotFoundError(str(path))
    return path


def run_command(command: str, cwd: Path) -> subprocess.CompletedProcess:
    return subprocess.run(
        ["bash", "-lc", command],
        cwd=str(cwd),
        text=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        timeout=600,
        check=False,
    )


def convert_episode(state: BrowserState, episode_id: str) -> dict[str, Any]:
    bag_dir = bag_dir_for_episode(state, episode_id)
    if not (bag_dir / "metadata.yaml").exists():
        raise ValueError("episode has no metadata.yaml")
    state.openvla.mkdir(parents=True, exist_ok=True)
    command = (
        "source /opt/ros/humble/setup.bash && "
        "source ros2_ws/install/setup.bash && "
        "ros2 run franka_data_collection convert_rosbag_to_openvla "
        f"--input {shell_quote(str(bag_dir))} "
        f"--output-dir {shell_quote(str(state.openvla))}"
    )
    result = run_command(command, state.root)
    if result.returncode != 0:
        raise RuntimeError(result.stdout)
    return {"output": result.stdout}


def make_video(state: BrowserState, episode_id: str) -> dict[str, Any]:
    openvla_dir = openvla_dir_for_episode(state, episode_id)
    if not (openvla_dir / "data.jsonl").exists():
        convert_episode(state, episode_id)
    video = openvla_dir / "replay.mp4"
    command = (
        "ffmpeg -y -framerate 10 "
        f"-i {shell_quote(str(openvla_dir / 'images' / '%06d.jpg'))} "
        "-c:v libx264 -pix_fmt yuv420p "
        f"{shell_quote(str(video))}"
    )
    result = run_command(command, state.root)
    if result.returncode != 0:
        raise RuntimeError(result.stdout)
    return {"video": str(video), "output": result.stdout}


def export_rlds(state: BrowserState) -> dict[str, Any]:
    command = (
        "source /opt/ros/humble/setup.bash && "
        "source ros2_ws/install/setup.bash && "
        "ros2 run franka_data_collection convert_rosbag_to_openvla "
        "--input datasets/rosbags "
        "--output-dir datasets/openvla_intermediate "
        "--target-hz 10 "
        "--action-chunk-size 16 && "
        "ros2 run franka_data_collection export_openvla_rlds "
        "--input datasets/openvla_intermediate "
        "--output-dir datasets/rlds "
        "--dataset-name franka_banana_rlds"
    )
    result = run_command(command, state.root)
    if result.returncode != 0:
        raise RuntimeError(result.stdout)
    manifest_path = state.root / "datasets" / "rlds" / "franka_banana_rlds" / "rlds_manifest.json"
    manifest = read_json(manifest_path, {}) or {}
    manifest["output"] = result.stdout
    return manifest


def remove_episode_from_manifest(manifest: Path, episode_id: str) -> bool:
    if not manifest.exists():
        return False
    kept = []
    changed = False
    for line in manifest.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        try:
            row = json.loads(line)
        except json.JSONDecodeError:
            kept.append(line)
            continue
        if row.get("episode_id") == episode_id:
            changed = True
            continue
        kept.append(json.dumps(row, ensure_ascii=False))
    if changed:
        manifest.write_text(("\n".join(kept) + "\n") if kept else "", encoding="utf-8")
    return changed


def delete_episode(state: BrowserState, episode_id: str) -> dict[str, Any]:
    if "/" in episode_id or episode_id in {"", ".", ".."}:
        raise ValueError("invalid episode id")
    bag_dir = bag_dir_for_episode(state, episode_id)
    openvla_dir = openvla_dir_for_episode(state, episode_id)
    log_path = bag_dir.parent / f"{episode_id}.rosbag.log"
    removed = []

    for path in [bag_dir, openvla_dir]:
        if path.exists():
            if path.is_dir():
                shutil.rmtree(path)
            else:
                path.unlink()
            removed.append(str(path))
    if log_path.exists():
        log_path.unlink()
        removed.append(str(log_path))

    manifests = [root / "episodes.jsonl" for root in state.rosbag_roots + state.openvla_roots]
    for manifest in manifests:
        if remove_episode_from_manifest(manifest, episode_id):
            removed.append(str(manifest) + " entry")
    return {"removed": removed}


def shell_quote(value: str) -> str:
    return "'" + value.replace("'", "'\"'\"'") + "'"


class Handler(BaseHTTPRequestHandler):
    state: BrowserState

    def log_message(self, fmt: str, *args: Any) -> None:
        sys.stderr.write("%s - %s\n" % (self.log_date_time_string(), fmt % args))

    def send_json(self, payload: Any, status: int = 200) -> None:
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def send_error_json(self, exc: Exception, status: int = 400) -> None:
        self.send_json({"error": str(exc)}, status=status)

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        try:
            if parsed.path == "/":
                data = HTML.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
            elif parsed.path == "/api/episodes":
                self.handle_episodes()
            elif parsed.path == "/api/episode":
                query = urllib.parse.parse_qs(parsed.query)
                self.handle_episode(query.get("id", [""])[0])
            elif parsed.path == "/media":
                query = urllib.parse.parse_qs(parsed.query)
                self.handle_media(query.get("path", [""])[0])
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except Exception as exc:
            self.send_error_json(exc)

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        length = int(self.headers.get("Content-Length", "0"))
        body = self.rfile.read(length).decode("utf-8") if length else "{}"
        try:
            payload = json.loads(body or "{}")
            if parsed.path == "/api/convert":
                self.send_json(convert_episode(self.state, str(payload.get("id", ""))))
            elif parsed.path == "/api/make_video":
                self.send_json(make_video(self.state, str(payload.get("id", ""))))
            elif parsed.path == "/api/export_rlds":
                self.send_json(export_rlds(self.state))
            elif parsed.path == "/api/delete":
                self.send_json(delete_episode(self.state, str(payload.get("id", ""))))
            else:
                self.send_error(HTTPStatus.NOT_FOUND)
        except Exception as exc:
            self.send_error_json(exc, status=500)

    def handle_episodes(self) -> None:
        episodes = [
            human_episode_summary(self.state, path, sequence=index)
            for index, path in enumerate(episode_dirs(self.state), start=1)
        ]
        self.send_json({"episodes": episodes})

    def handle_episode(self, episode_id: str) -> None:
        dirs = episode_dirs(self.state)
        sequence_by_id = {path.name: index for index, path in enumerate(dirs, start=1)}
        bag_dir = bag_dir_for_episode(self.state, episode_id)
        if not bag_dir.exists():
            raise FileNotFoundError(episode_id)
        summary = human_episode_summary(self.state, bag_dir, sequence=sequence_by_id.get(episode_id))
        topics = topic_summary(bag_dir)
        metadata = read_json(bag_dir / "metadata.json", {}) or {}
        openvla_dir = openvla_dir_for_episode(self.state, episode_id)
        frames = frame_rows(openvla_dir)
        video = openvla_dir / "replay.mp4"
        log_path = bag_dir.parent / f"{episode_id}.rosbag.log"
        log_text = ""
        if log_path.exists():
            try:
                log_text = log_path.read_text(encoding="utf-8", errors="replace")[-12000:]
            except OSError:
                log_text = ""
        self.send_json(
            {
                "episode": summary,
                "topics": topics,
                "metadata": metadata,
                "converted": bool(frames),
                "converted_summary": converted_summary(openvla_dir),
                "validation": validation_summary(self.state, episode_id),
                "frames": frames,
                "video_abs": str(video.resolve()) if video.exists() else "",
                "rosbag_log": log_text,
            }
        )

    def handle_media(self, raw_path: str) -> None:
        path = safe_path(self.state, raw_path)
        suffix = path.suffix.lower()
        content_type = {
            ".jpg": "image/jpeg",
            ".jpeg": "image/jpeg",
            ".png": "image/png",
            ".mp4": "video/mp4",
        }.get(suffix, "application/octet-stream")
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", type=Path, default=Path.cwd())
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=7860)
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    state = BrowserState(args.root, args.host, args.port)
    Handler.state = state
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"Franka data browser: http://{args.host}:{args.port}", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()


if __name__ == "__main__":
    main()
