#!/usr/bin/env python3
"""AGC 黑盒录包与联合诊断 CLI（MCAP + 环形缓存 + PX4 `.ulg` + PlotJuggler 布局）。

子命令：
- `record`  ：按需或环形缓存模式启动 `ros2 bag record -s mcap`（默认排除 1152^2 原始图像）；
- `archive` ：将已有 run 目录的双机 PX4 `.ulg` 与标准 PlotJuggler 布局打包成联合清单；
- `inspect` ：校验并打印一个 run 目录下的 `blackbox_manifest.json` 摘要；
- `hop-latency`：离线输出仿真数据年龄与墙钟逐跳延迟。
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))

import blackbox  # noqa: E402


def _cmd_record(args: argparse.Namespace) -> int:
    dest_dir = Path(args.out_dir).resolve()
    recorder = blackbox.BlackboxRecorder(
        mode=args.mode,
        bag_name=args.bag_name,
        ring_window_s=args.window_s,
        ring_backend=args.ring_backend,
        use_sim_time=not args.wall_time,
        include_grids=args.include_grids,
        include_footprints=args.include_footprints,
        include_raw_images=args.include_raw_images,
        direct_output_dir=(dest_dir / args.bag_name if args.mode == 'always' else None),
        step_mode=args.step_mode,
        command_source=args.command_source,
    )
    wall_start = time.time()
    info = recorder.start()
    if not info.get('enabled'):
        print('[blackbox] 未启动录包：%s' % info.get('error', 'mode=off'), file=sys.stderr)
        return 0 if args.mode == 'off' else 1

    stop_flag = {'stop': False}

    def _on_sig(_sig: int, _frame: object) -> None:
        stop_flag['stop'] = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    t0 = time.monotonic()
    try:
        while not stop_flag['stop']:
            if args.duration_s > 0 and (time.monotonic() - t0) >= args.duration_s:
                break
            time.sleep(0.2)
    finally:
        bag_report = recorder.finish(
            dest_dir,
            force_persist=args.persist_on_exit,
            metrics_dir=dest_dir.parent / 'metrics',
        )
        ulog_report = blackbox.collect_px4_ulogs(
            dest_dir.parent / 'px4_logs',
            agc_root=ROOT,
            px4_run_root=args.px4_run_root or None,
            wall_start_unix_s=wall_start,
        )
        manifest_info = blackbox.write_blackbox_manifest(
            dest_dir.parent,
            bag_report=bag_report,
            ulog_report=ulog_report,
        )
    print(json.dumps(manifest_info, indent=2, ensure_ascii=False))
    return 0


def _cmd_archive(args: argparse.Namespace) -> int:
    run_dir = Path(args.run_dir).resolve()
    ulog_report = blackbox.collect_px4_ulogs(
        run_dir / 'px4_logs',
        agc_root=ROOT,
        px4_run_root=args.px4_run_root or None,
        wall_start_unix_s=args.since_unix,
    )
    bag_dir = Path(args.bag_dir).resolve() if args.bag_dir else None
    mcaps = blackbox.list_mcap_segments(bag_dir) if bag_dir else []
    bag_report = {
        'mode': 'external',
        'persisted': bool(mcaps),
        'bag_dir': str(bag_dir) if bag_dir else None,
        'mcap_files': [p.name for p in mcaps],
        'total_bytes': sum(p.stat().st_size for p in mcaps if p.is_file()),
        'raw_images_excluded': True,
        'trigger_reasons': [],
    }
    manifest = blackbox.write_blackbox_manifest(
        run_dir,
        bag_report=bag_report,
        ulog_report=ulog_report,
        scene=args.scene,
        terminal_state=args.terminal_state or None,
        reason_code=args.reason_code or None,
    )
    print(json.dumps(manifest, indent=2, ensure_ascii=False))
    return 0


def _cmd_inspect(args: argparse.Namespace) -> int:
    target = Path(args.path).resolve()
    manifest_path = target if target.is_file() else target / 'blackbox_manifest.json'
    if not manifest_path.is_file():
        print('[blackbox] 未找到清单：%s' % manifest_path, file=sys.stderr)
        return 1
    doc = json.loads(manifest_path.read_text(encoding='utf-8'))
    print(json.dumps(doc, indent=2, ensure_ascii=False))
    return 0


def _cmd_align(args: argparse.Namespace) -> int:
    target = Path(args.path).resolve()
    manifest_path = target if target.is_file() else target / 'blackbox_manifest.json'
    doc: dict | None = None
    bag_dir = Path(args.bag_dir).resolve() if args.bag_dir else None
    ulog_report: dict = {'vehicles': {}}
    if manifest_path.is_file():
        doc = json.loads(manifest_path.read_text(encoding='utf-8'))
        if bag_dir is None and (doc.get('bag') or {}).get('bag_dir'):
            bag_dir = Path(doc['bag']['bag_dir'])
        if isinstance(doc.get('px4_ulogs'), dict):
            ulog_report = doc['px4_ulogs']
    if args.ulog:
        vehicles = dict(ulog_report.get('vehicles') or {})
        for idx, ulog_arg in enumerate(args.ulog):
            if '=' in ulog_arg:
                role, upath = ulog_arg.split('=', 1)
            else:
                role, upath = ('own' if idx == 0 else 'target_%d' % idx), ulog_arg
            vehicles[role.strip()] = {'role': role.strip(), 'archived_path': str(Path(upath).resolve())}
        ulog_report = dict(ulog_report, vehicles=vehicles, count=len(vehicles))

    alignment = blackbox.compute_timeline_alignment(
        bag_dir,
        ulog_report,
        clock_start_s=args.clock_start_s,
    )
    if args.write and doc is not None:
        doc.setdefault('plotjuggler', {})['timeline_alignment'] = alignment
        manifest_path.write_text(
            json.dumps(doc, indent=2, ensure_ascii=False, sort_keys=True) + '\n',
            encoding='utf-8',
        )
    print(json.dumps(alignment, indent=2, ensure_ascii=False))
    return 0


def _wall_budget(value: str) -> tuple[str, float]:
    key, sep, number = value.partition('=')
    try:
        budget = float(number)
    except ValueError:
        budget = float('nan')
    if not sep or key not in blackbox.WALL_BUDGET_METRICS or not math.isfinite(budget) or budget <= 0:
        raise argparse.ArgumentTypeError('expected known wall metric=positive_ms: ' + ', '.join(blackbox.WALL_BUDGET_METRICS))
    return key, budget


def _cmd_hop_latency(args: argparse.Namespace) -> int:
    run = Path(args.run_dir).resolve()
    try:
        report = blackbox.write_latency_breakdown(
            run, Path(args.bag_dir).resolve() if args.bag_dir else None,
            step_mode=args.step_mode, command_source=args.command_source,
            wall_budgets_ms=dict(args.wall_budget_ms),
        )
    except (OSError, ValueError) as exc:
        print(f'[blackbox] 无法写入延迟报告：{exc}', file=sys.stderr)
        return 1
    print(json.dumps({'status': report['status'], 'reason': report.get('reason'),
                      'report': str(run / 'metrics' / 'latency_breakdown.json')}, ensure_ascii=False))
    return 0


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description='AGC 黑盒 MCAP + PX4 ULog 联合归档工具')
    sub = ap.add_subparsers(dest='cmd', required=True)

    p_rec = sub.add_parser('record', help='运行 MCAP 黑盒录包并在退出时归档')
    p_rec.add_argument('--mode', default='ring', choices=blackbox.VALID_MODES)
    p_rec.add_argument('--out-dir', required=True, help='bags 落盘目录（如 experiments/.../bags）')
    p_rec.add_argument('--bag-name', default='blackbox')
    p_rec.add_argument('--window-s', type=float, default=blackbox.DEFAULT_RING_WINDOW_S)
    p_rec.add_argument('--ring-backend', default='segmented', choices=blackbox.VALID_RING_BACKENDS)
    p_rec.add_argument('--duration-s', type=float, default=0.0, help='>0 时到时自动停止')
    p_rec.add_argument('--persist-on-exit', action='store_true', help='退出时强制落盘环形缓存')
    p_rec.add_argument('--px4-run-root', default='')
    p_rec.add_argument('--wall-time', action='store_true', help='禁用 --use-sim-time')
    p_rec.add_argument('--step-mode', choices=('realtime', 'lockstep_sync'))
    p_rec.add_argument('--command-source', help='记录实际使用的地面命令来源')
    p_rec.add_argument('--include-grids', action='store_true')
    p_rec.add_argument('--include-footprints', action='store_true',
                       help='额外录制重型 /agc/obstacle_footprints（单帧 ~1.6e5 点，默认关闭）')
    p_rec.add_argument('--include-raw-images', action='store_true')
    p_rec.set_defaults(fn=_cmd_record)

    p_arc = sub.add_parser('archive', help='归档双机 PX4 .ulg + PlotJuggler 布局到 run 目录')
    p_arc.add_argument('--run-dir', required=True)
    p_arc.add_argument('--px4-run-root', default='')
    p_arc.add_argument('--bag-dir', default='')
    p_arc.add_argument('--since-unix', type=float, default=0.0)
    p_arc.add_argument('--scene', default='')
    p_arc.add_argument('--terminal-state', default='')
    p_arc.add_argument('--reason-code', default='')
    p_arc.set_defaults(fn=_cmd_archive)

    p_ins = sub.add_parser('inspect', help='查看黑盒联合诊断清单')
    p_ins.add_argument('path', help='run 目录或 blackbox_manifest.json 路径')
    p_ins.set_defaults(fn=_cmd_inspect)

    p_aln = sub.add_parser('align', help='导出 MCAP /clock 与 PX4 .ulg 的时间轴偏移（供 PlotJuggler 对齐）')
    p_aln.add_argument('path', help='run 目录或 blackbox_manifest.json 路径')
    p_aln.add_argument('--bag-dir', default='', help='显式指定 MCAP bag 目录')
    p_aln.add_argument('--ulog', action='append', default=[], help='额外指定 [role=]<path.ulg>')
    p_aln.add_argument('--clock-start-s', type=float, default=None, help='显式覆盖 ROS /clock 基准（秒）')
    p_aln.add_argument('--write', action='store_true', help='将计算的偏移写回 blackbox_manifest.json')
    p_aln.set_defaults(fn=_cmd_align)

    p_lat = sub.add_parser('hop-latency', help='离线拆解仿真数据年龄和墙钟逐跳延迟')
    p_lat.add_argument('run_dir', help='运行目录（写入 metrics/latency_breakdown.json）')
    p_lat.add_argument('--bag-dir', help='覆盖 MCAP 目录或单个 .mcap 路径')
    p_lat.add_argument('--step-mode', choices=('realtime', 'lockstep_sync'), help='显式指定步进模式')
    p_lat.add_argument('--command-source', help='记录的地面命令来源；rl 启用规划路径到 RL 跳')
    p_lat.add_argument('--wall-budget-ms', action='append', type=_wall_budget, default=[], metavar='METRIC=MS',
                       help='设置已知墙钟预算，可重复（不把 as-of 窗口当预算）')
    p_lat.set_defaults(fn=_cmd_hop_latency)

    args = ap.parse_args(argv)
    return int(args.fn(args))


if __name__ == '__main__':
    sys.exit(main())
