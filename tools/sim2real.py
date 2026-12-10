#!/usr/bin/env python3
# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Sim2Real alignment tool (design/sim2real_alignment.md): command-line entry.

    python tools/sim2real.py report --robot g1d [--recording <id>] [--layers joints,base,camera] [--out <dir>]

Phase 0 ships ``report`` (the joint layer + aligned-vs-baseline). ``board gen`` / ``camera`` / ``task`` land with
their phases (1 / 2 / 4).
"""

from __future__ import annotations

import argparse
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, REPO)

from launcher import align_report
from launcher.dds_link import list_recordings


def _pick_recording(robot: str, recording: str | None) -> str:
    if recording:
        return recording
    for meta in list_recordings():
        if meta.get("robot") == robot:
            return meta["id"]
    raise SystemExit(f"没有 {robot} 的录制（或先指定 --recording）")


def cmd_report(args):
    rid = _pick_recording(args.robot, args.recording)
    layers = None if not args.layers else [s.strip() for s in args.layers.split(",") if s.strip()]
    out = align_report.report(rid, layers, args.out)
    rep = align_report.build_report(rid, layers)
    print(f"报告：{out['html']}")
    print(f"JSON：{out['report']}")
    print(f"录制：{rid}")
    for name, lyr in rep["layers"].items():
        print(f"  {name:<7} {lyr.get('verdict', '?')}")
    return 0


def cmd_optimize(args):
    """End-to-end joint optimisation in the running calibration simulator (needs sim_api; see launcher/align_optimize)."""
    import json

    from launcher import align_optimize
    from launcher.dds_link import read_meta
    from launcher.sim_api_client import SimApiClient

    rid = _pick_recording(args.robot, args.recording)
    if args.result:  # a saved result: only (dry-run) apply it
        with open(args.result) as f:
            res = json.load(f)
    else:
        joints = [s.strip() for s in args.joints.split(",")] if args.joints else None
        # "t0,t1;t0,t1": several windows of the plan (seconds since t_run)
        wins = lambda v: [[float(x) for x in w.split(",")] for w in v.split(";") if w.strip()] if v else None  # noqa: E731
        cands = None
        if args.candidate:  # an optimize.json to score as well (its "best")
            with open(args.candidate) as f:
                cands = {"candidate": json.load(f)["best"]}
        res = SimApiClient(args.port).call("align_optimize", timeout=6 * 3600, rid=rid, joints=joints,
                                           windows=wins(args.window), val_windows=wins(args.val_window),
                                           evaluate_only=args.evaluate, candidates=cands,
                                           params=[x.strip() for x in args.params.split(",")] if args.params else None,
                                           bounds={k: [float(x) for x in v.split(":")] for k, v in
                                                   (b.split("=") for b in (args.bounds or "").split(",") if b)},
                                           popsize=args.popsize, max_iter=args.max_iter)
        res.pop("_meta", None)
        if args.evaluate:
            print(f"窗口 {res['windows']}（平均位置 RMS °）")
            for name, c in res["candidates"].items():
                print(f"  {name:10s} {c['mean_deg']}   各窗口 {c['per_window']}")
            return 0
        out = os.path.join(align_report.alignment_dir(rid), "optimize.json")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        with open(out, "w") as f:
            json.dump(res, f, ensure_ascii=False, indent=1)
        print(f"结果：{out}")
    print(f"优化窗口 {res.get('windows')}（平均 RMS °）：{res['train']}")
    v = res.get("validation") or {}
    print(f"留出窗口 {v.get('windows')}：全 0 {v.get('zero')}，当前辨识 {v.get('current')}，优化 {v.get('best')}")
    print(f"优化结果：{res['best']}")
    if args.apply or args.dry_run:
        r = align_optimize.apply(read_meta(rid)["robot"], res, rid, dry_run=args.dry_run)
        print(r["diff"] if args.dry_run else f"已写入 {r['file']}（仿真下次启动生效）")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)

    rp = sub.add_parser("report", help="离线用已有录制出对齐报告（阶段 0）")
    rp.add_argument("--robot", required=True, help="机器人（g1d / h2d / r1a7d …）")
    rp.add_argument("--recording", default=None, help="录制 id；缺省用该机器人最新的录制")
    rp.add_argument("--layers", default=None, help="逗号分隔：joints,base,camera,task（缺省全部）")
    rp.add_argument("--out", default=None, help="输出目录（缺省 data/launcher/alignment/<录制 id>/）")
    rp.set_defaults(func=cmd_report)

    op = sub.add_parser("optimize", help="在运行中的校准空场景里，按位置误差端到端优化手臂关节参数")
    op.add_argument("--robot", required=True)
    op.add_argument("--recording", default=None, help="手臂激励录制 id；缺省用该机器人最新的录制")
    op.add_argument("--joints", default=None, help="逗号分隔的关节名（缺省全部激励关节）")
    op.add_argument("--window", default=None,
                    help="t0,t1[;t0,t1…]：只重放并优化激励计划的这几段（秒，自 t_run 起，见 arm_excite.json segments），"
                         "每段从真机在 t0 的状态开始；缺省整段激励")
    op.add_argument("--val-window", default=None, help="t0,t1[;t0,t1…]：留出窗口（不参与优化）；--apply 要求优化结果在这里优于当前参数")
    op.add_argument("--evaluate", action="store_true", help="不优化：只比较全 0 与当前仿真参数（及 --candidate）")
    op.add_argument("--candidate", default=None, help="与 --evaluate 一起：同时评估这个 optimize.json 的结果（可来自另一段录制）")
    op.add_argument("--bounds", default=None,
                    help="搜索范围覆盖，如 coulomb=0:4,armature=0:0.1（缺省 armature 0:0.08 coulomb 0:1.5 bias -1:1 gravity_scale -0.5:0.5）")
    op.add_argument("--params", default=None,
                    help="优化哪些参数（armature,viscous,coulomb,bias,gravity_scale 中选；缺省 armature,coulomb,bias,gravity_scale）")
    op.add_argument("--popsize", type=int, default=10)
    op.add_argument("--max-iter", type=int, default=10)
    op.add_argument("--port", type=int, default=55570, help="仿真 API 端口")
    op.add_argument("--result", default=None, help="用已保存的 optimize.json，不重新优化")
    op.add_argument("--apply", action="store_true", help="留出窗口优于当前辨识时写入 robots/sysid/<robot>.py")
    op.add_argument("--dry-run", action="store_true", help="只显示将写入的 diff")
    op.set_defaults(func=cmd_optimize)

    args = ap.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
