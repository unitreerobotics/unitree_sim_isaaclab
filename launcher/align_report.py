# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Sim2Real alignment report (design/sim2real_alignment.md, phase 0).

One alignment = one report under ``data/launcher/alignment/<id>/``:

* ``report.json`` - structured result (tools / scripts / agents consume it);
* ``report.html`` - self-contained page (to send to the team).

The report is layered (joints / base / camera / task). Every layer reports a ``summary``, ``per_*`` detail and a
``verdict`` (pass / warn / fail / skipped). A layer without data is ``skipped`` with a reason and does not block the
others.

Phase 0 ships the report core and the joint layer: the joint results of ``launcher/calib.py`` ``analyze_joints``
(radians) are summarised in degrees, and the aligned-vs-baseline replayed-simulator runs (``sim_runs/<tag>/``) are
compared. Base / camera / task layers are stubbed to ``skipped`` until their phases land.
"""

from __future__ import annotations

import json
import math
import os
import subprocess
import time
from typing import Optional

from launcher import calib
from launcher.config import REPO, DATA_DIR
from launcher.dds_link import rec_dir, read_meta, sim_run_tags

FORMAT = "sim2real_alignment"
VERSION = 1

# Phase-0 placeholders (design/sim2real_alignment.md §4): calibrated from existing recordings in phase 0.
DEFAULT_THRESHOLDS = {
    "joints": {"rms_deg": {"pass": 1.0, "warn": 2.0}},       # worst moving joint RMS
    "base": {"endpoint": {"pass": (0.03, 5.0), "warn": (0.08, 12.0)}},  # (m, deg)
    "camera": {"pixel_p95": {"pass": 2.0, "warn": 5.0}},
    "task": {"corr": {"pass": 0.9, "warn": 0.7}},
}

_DEG = 180.0 / math.pi


def alignment_dir(report_id: str) -> str:
    return os.path.join(DATA_DIR, "alignment", report_id)


# ------------------------------------------------------------------------------------------------ context
def _git(*args) -> Optional[str]:
    try:
        return subprocess.run(["git", *args], cwd=REPO, capture_output=True, text=True, timeout=5).stdout.strip() or None
    except Exception:  # noqa: BLE001
        return None


def context(meta: dict, sysid_file: Optional[str] = None) -> dict:
    """The traceability header (design/sim2real_alignment.md §1). Missing values are null, never guessed."""
    try:
        from importlib.metadata import version as _version
        isaac_version = _version("isaaclab")
    except Exception:  # noqa: BLE001
        isaac_version = None
    return {
        "robot": meta.get("robot"),
        "recording": meta.get("id"),
        "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "git_commit": _git("rev-parse", "HEAD"),
        "git_dirty": bool(_git("status", "--porcelain")),
        "isaac_version": isaac_version,
        "device": meta.get("device"),
        "calibration_file": meta.get("calibration_file"),
        "calibration_device_id": None,
        "calibration_sha256": None,
        "sysid_file": sysid_file,
        "board": None,
    }


# ------------------------------------------------------------------------------------------------ joints
def _quantiles(values: list, worst: dict) -> dict:
    if not values:
        return {"n": 0, "median": None, "p95": None, "worst": None}
    v = sorted(float(x) for x in values)
    p95 = v[min(len(v) - 1, int(math.ceil(0.95 * len(v)) - 1))]
    return {"n": len(v), "median": round(float(v[len(v) // 2]), 3), "p95": round(float(p95), 3),
            "worst": worst if worst else None}


def _worst(joints: list, key: str, key_deg: bool = False) -> Optional[dict]:
    """The joint with the largest ``key`` (radians converted to degrees when ``key_deg``)."""
    rows = [j for j in joints if j.get(key) is not None]
    if not rows:
        return None
    w = max(rows, key=lambda j: abs(float(j[key])))
    v = float(w[key]) * (_DEG if key_deg else 1.0)
    return {"name": w.get("name"), "value": round(float(v), 3)}


def per_joint_deg(joints: list) -> list:
    """Per-joint rows with the radian fields (rms / max / bias / track_*) converted to degrees."""
    out = []
    for j in joints:
        row = {k: v for k, v in j.items() if k != "plot"}
        for k in ("bias", "rms", "max", "track_real", "track_sim"):
            if row.get(k) is not None:
                row[k] = round(float(row[k]) * _DEG, 4)
        out.append(row)
    return out


def summarize_joints(joints_result: Optional[dict], thresholds: dict) -> dict:
    """Joint-layer report from one ``calib.analyze_joints`` result (radians -> degrees)."""
    if not joints_result:
        return {"status": "skipped", "verdict": "skipped",
                "reason": "没有关节分析结果（需要真机与仿真的 rt/lowstate）"}
    joints = joints_result.get("joints") or []
    moving = [j for j in joints if j.get("moving")]
    commanded = [j for j in joints if j.get("commanded") and j.get("moving")]
    notes = list(joints_result.get("notes") or [])
    if not moving:
        return {"status": "skipped", "verdict": "skipped", "notes": notes,
                "reason": "关节几乎没有运动（无 moving 关节）"}

    summary = {
        "rms_deg": _quantiles([j["rms"] * _DEG for j in moving], _worst(moving, "rms", key_deg=True)),
        "max_deg": _quantiles([j["max"] * _DEG for j in moving], _worst(moving, "max", key_deg=True)),
        "lag_ms": _quantiles([j.get("lag_ms") for j in moving if j.get("lag_ms") is not None],
                             _worst(moving, "lag_ms")),
        "track_gap_deg": None,  # sim - real tracking RMS (degrees), median over moving joints
        "commanded_moving": len(commanded),
        "moving": len(moving),
    }
    gaps = [j["track_sim"] - j["track_real"] for j in moving
            if j.get("track_sim") is not None and j.get("track_real") is not None]
    if gaps:
        gaps = [g * _DEG for g in gaps]
        summary["track_gap_deg"] = {"n": len(gaps), "median": round(float(sorted(gaps)[len(gaps) // 2]), 3)}

    worst_rms = summary["rms_deg"]["worst"]["value"] if summary["rms_deg"]["worst"] else None
    t = thresholds.get("joints", {}).get("rms_deg", DEFAULT_THRESHOLDS["joints"]["rms_deg"])
    verdict = "skipped"
    if worst_rms is not None:
        verdict = "pass" if worst_rms <= t["pass"] else ("warn" if worst_rms <= t["warn"] else "fail")

    return {"status": "ok", "verdict": verdict, "summary": summary, "per_joint": per_joint_deg(joints),
            "notes": notes}


def compare_joints(base: Optional[dict], aligned: Optional[dict]) -> dict:
    """aligned - baseline per moving joint (positive improvement = the aligned simulator tracks better)."""
    b = {j["name"]: j for j in (base or {}).get("joints", []) if j.get("moving")}
    a = {j["name"]: j for j in (aligned or {}).get("joints", []) if j.get("moving")}
    rows = []
    for name in sorted(set(b) & set(a)):
        rows.append({"name": name,
                     "baseline_rms_deg": round(b[name]["rms"] * _DEG, 3),
                     "aligned_rms_deg": round(a[name]["rms"] * _DEG, 3),
                     "improvement_deg": round((b[name]["rms"] - a[name]["rms"]) * _DEG, 3)})
    return {"joints": rows, "n": len(rows)}


# ------------------------------------------------------------------------------------------------ layers
def _joints_layer(d: str, meta: dict, thresholds: dict) -> dict:
    tags = sim_run_tags(meta["id"])
    if tags:  # replayed runs under sim_runs/<tag>/
        raw = {tag: calib.analyze_joints(d, meta, sim_dir=tag) for tag in tags}
        runs = {tag: summarize_joints(raw[tag], thresholds) for tag in tags}
        # which run the layer's own summary / verdict is about: aligned > single > baseline > newest
        display = ("aligned" if "aligned" in runs
                   else "single" if "single" in runs
                   else "baseline" if "baseline" in runs
                   else tags[0])
        layer = dict(runs[display])
        layer["runs"] = {tag: {"verdict": r["verdict"], "summary": r.get("summary")} for tag, r in runs.items()}
        if "baseline" in raw and display != "baseline":
            layer["aligned_baseline"] = compare_joints(raw["baseline"], raw[display])
        return layer
    # old recordings keep their simulator data at the recording root
    sim_file = os.path.join(d, "sim__rt__lowstate.bin")
    if os.path.isfile(sim_file):
        layer = summarize_joints(calib.analyze_joints(d, meta), thresholds)
        layer["runs"] = {"single": {"verdict": layer["verdict"], "summary": layer.get("summary")}}
        return layer
    return {"status": "skipped", "verdict": "skipped",
            "reason": "没有仿真数据（需把这段录制“回放到仿真”，或录制时同时连接仿真）"}


def _base_layer(analysis: dict) -> dict:
    base = (analysis or {}).get("base")
    if not base or not base.get("axes"):
        return {"status": "skipped", "verdict": "skipped", "reason": "这段录制没有底盘命令 / 状态数据"}
    return {"status": "ok", "verdict": "skipped", "axes": base["axes"], "notes": base.get("notes"),
            "note": "阶段 2 增加标准动作验证；这里沿用 analyze_base 的响应拟合结果"}


def _camera_layer() -> dict:
    return {"status": "skipped", "verdict": "skipped", "reason": "相机层（标定板检测 + 误差）在阶段 1/2 实现"}


def _task_layer() -> dict:
    return {"status": "skipped", "verdict": "skipped", "reason": "任务层在阶段 4 实现"}


# ------------------------------------------------------------------------------------------------ build
def build_report(rid: str, layers: Optional[list] = None, thresholds: Optional[dict] = None) -> dict:
    """Assemble report.json for recording ``rid`` from its saved analysis.json (re-analysed per sim_runs tag)."""
    meta = read_meta(rid)
    if meta is None:
        raise ValueError(f"录制不存在: {rid}")
    d = rec_dir(rid)
    thr = {**DEFAULT_THRESHOLDS, **(thresholds or {})}
    analysis = calib.load_analysis(rid)
    if analysis is None:
        analysis = calib.analyze(rid)  # (re)compute: also re-runs analyze_joints on the root sim data, kept for compat
    want = set(layers or ["joints", "base", "camera", "task"])
    result = {
        "format": FORMAT, "version": VERSION, "id": rid,
        "created": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "context": context(meta, (analysis or {}).get("sysid_file")),
        "thresholds": thr,
        "layers": {},
    }
    if "joints" in want:
        result["layers"]["joints"] = _joints_layer(d, meta, thr)
    if "base" in want:
        result["layers"]["base"] = _base_layer(analysis)
    if "camera" in want:
        result["layers"]["camera"] = _camera_layer()
    if "task" in want:
        result["layers"]["task"] = _task_layer()
    return result


def write_report(report: dict, out_dir: Optional[str] = None) -> dict:
    out = out_dir or alignment_dir(report["id"])
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "report.json"), "w") as f:
        json.dump(report, f, indent=2, ensure_ascii=False)
    with open(os.path.join(out, "report.html"), "w") as f:
        f.write(render_html(report))
    return {"dir": out, "report": os.path.join(out, "report.json"), "html": os.path.join(out, "report.html")}


def report(rid: str, layers: Optional[list] = None, out_dir: Optional[str] = None) -> dict:
    rep = build_report(rid, layers)
    return write_report(rep, out_dir)


# ------------------------------------------------------------------------------------------------ html
def _verdict_badge(v: str) -> str:
    color = {"pass": "#1a7f37", "warn": "#b35900", "fail": "#c62828", "skipped": "#757575"}.get(v, "#757575")
    label = {"pass": "通过", "warn": "注意", "fail": "不通过", "skipped": "跳过"}.get(v, v)
    return f'<span style="background:{color};color:#fff;padding:2px 10px;border-radius:10px;font-size:12px">{label}</span>'


def _table(rows: list, cols: list) -> str:
    if not rows:
        return "<p><i>（无数据）</i></p>"
    head = "".join(f"<th>{c}</th>" for c in cols)
    body = ""
    for r in rows:
        body += "<tr>" + "".join(f"<td>{r.get(c, '') if isinstance(r, dict) else ''}</td>" for c in cols) + "</tr>"
    return f'<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table>'


def _joints_html(layer: dict) -> str:
    if layer.get("status") == "skipped":
        return f"<p>{layer.get('reason', '无数据')}</p>"
    s = layer.get("summary") or {}
    parts = []
    rms = s.get("rms_deg") or {}
    if rms.get("median") is not None:
        parts.append(f"RMS 中位 {rms['median']}° · P95 {rms['p95']}° · 最差 "
                     f"{rms['worst']['name']} {rms['worst']['value']}°")
    lag = s.get("lag_ms") or {}
    if lag.get("median") is not None:
        parts.append(f"滞后中位 {lag['median']} ms")
    gap = s.get("track_gap_deg") or {}
    if gap.get("median") is not None:
        parts.append(f"跟踪差(仿真-真机)中位 {gap['median']}°")
    html = "<p>" + " · ".join(parts) + "</p>" if parts else ""
    ab = layer.get("aligned_baseline")
    if ab:
        html += "<h4>对齐前后（aligned - baseline）</h4>"
        html += _table(ab.get("joints", []), ["name", "baseline_rms_deg", "aligned_rms_deg", "improvement_deg"])
    html += "<h4>逐关节</h4>"
    html += _table(layer.get("per_joint", []),
                   ["name", "bias", "rms", "max", "lag_ms", "corr", "track_real", "track_sim"])
    return html


def render_html(report: dict) -> str:
    ctx = report.get("context") or {}
    layers = report.get("layers") or {}
    rows = "".join(f"<tr><th>{k}</th><td>{v}</td></tr>" for k, v in ctx.items() if v is not None)
    layer_html = ""
    for name, lyr in layers.items():
        body = _joints_html(lyr) if name == "joints" else (
            f"<p>{lyr.get('reason') or lyr.get('note') or '（无数据）'}</p>")
        layer_html += (f"<section><h3>{name} {_verdict_badge(lyr.get('verdict'))}</h3>{body}</section>")
    return f"""<!doctype html>
<html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Sim2Real 对齐报告 · {report.get('id')}</title>
<style>
 body{{font-family:-apple-system,'Segoe UI',Roboto,'Helvetica Neue',sans-serif;max-width:960px;margin:24px auto;
      padding:0 16px;color:#1f2328;background:#fff}}
 h1{{font-size:22px}} h2{{font-size:16px;margin-top:28px}} h3{{font-size:15px}} h4{{font-size:13px;margin:16px 0 8px}}
 table{{border-collapse:collapse;width:100%;font-size:12px;margin:8px 0}}
 th,td{{border:1px solid #d0d7de;padding:5px 8px;text-align:left}}
 th{{background:#f6f8fa}}
 section{{border:1px solid #d0d7de;border-radius:6px;padding:12px 16px;margin:16px 0}}
 .ctx td{{font-family:monospace;font-size:12px;word-break:break-all}}
</style>
<h1>Sim2Real 对齐报告</h1>
<p style="color:#57606a">录制 {report.get('id')} · 生成 {report.get('created')}</p>
<h2>报告头</h2><table class="ctx">{rows}</table>
<h2>分层结果</h2>{layer_html}
</html>"""


if __name__ == "__main__":
    import sys

    rep = build_report(sys.argv[1])
    print(json.dumps(rep, ensure_ascii=False, indent=2))
