#!/usr/bin/env python3
"""`run_demo.sh` 的 Python 侧入口（shell 负责 source / 参数收敛 / 人话错误的外观）。

子命令：

 * `preflight` —— start 前的**阻断性**检查（轻于 doctor：只查会直接导致失败的环境项）；
 * `doctor` —— 完整预检（14 项，≤30 s，不启任何仿真）；
 * `start` —— 一次完整演示（见 `start.DemoRun`）；
 * `stop` —— 按 PID/PGID 回收（幂等，可跨终端）；
 * `status` —— 只读现状；
 * `compare` —— GUI ↔ headless 等价核验（口径来自预登记文件）。

为什么 shell + Python 分工：预检要 source ROS 环境、管进程组、调 `colcon`，shell 最直接；
预检项与状态轮询逻辑复杂，拆 Python 模块由 shell 调用
（设计原则 1）。
"""

import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

import common          # noqa: E402
import doctor          # noqa: E402

# Pure validation is also used by preflight before ROS/workspace availability is known.
sys.path.insert(0, os.path.join(common.ROOT, 'src', 'agc_sim'))
from agc_sim.render_fidelity import RENDER_ARGUMENT_NAMES, gz_server_only, resolve_fidelity_preset  # noqa: E402


_FIDELITY_OPTIONS = ('fidelity_preset', 'viz', 'step_mode', 'car_enable_lidar', 'px4_sim_model',
                     *RENDER_ARGUMENT_NAMES)


def resolve_demo_fidelity(args):
    extra = list(getattr(args, 'extra', None) or ())
    selected = {key: value for arg in extra for key, sep, value in [arg.partition(':=')]
                if sep and key in (*_FIDELITY_OPTIONS, 'gz_args')}
    for key in _FIDELITY_OPTIONS:
        value = getattr(args, key, None)
        if value is not None:
            selected[key] = value
    preset = selected.pop('fidelity_preset', None)
    headless = args.headless
    if getattr(args, 'viz', None) is None:
        for arg in reversed(extra):
            if arg.startswith('viz:'):
                selected['viz'] = arg.partition(':')[2].removeprefix('=')
                break
    if preset is None and 'viz' not in selected:
        selected['viz'] = not (gz_server_only(selected['gz_args']) if 'gz_args' in selected else headless)
    fidelity = resolve_fidelity_preset(
        preset, backend=args.backend or None, headless=headless, entities=args.entities or 'all',
        default_backend=common.DEFAULT_BACKEND, **selected)
    forwarded = {key: value for key, value in selected.items() if key != 'viz'}
    if preset is not None:
        forwarded['fidelity_preset'] = preset
    return fidelity, forwarded, [arg for arg in extra if arg.partition(':=')[0] not in forwarded
                                 and not arg.startswith('viz:')]



# 安全层**执行开关**的取值口径（ADR-0045 (k)）：'' / 'on' / 'true' = 不显式关（沿用 yaml 的 true）；
# 'off' / 'false' = 只判定不执行。只接受这四个词，其余一律拒绝——静默兜底会让
# "想关却没关"变成最危险的一类失败。
SAFETY_ENFORCE_ON = {'', 'on', 'true'}
SAFETY_ENFORCE_OFF = {'off', 'false'}


def parse_safety_enforce(value):
    """'--safety-enforce' → None（不传）/ False（关闭）/ True（显式开启）。"""
    word = (value or '').strip().lower()
    if word in SAFETY_ENFORCE_ON:
        return None if word == '' else True
    if word in SAFETY_ENFORCE_OFF:
        return False
    raise ValueError('未知安全层执行开关：%r' % value)


def world_map_catalog(*, grouped=False):
    """从地图登记读取所有地图和缺省值，工作台同时读取用途分组。"""
    import importlib.util
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
    path = os.path.join(root, 'src', 'agc_sim', 'agc_sim', 'world_map.py')
    spec = importlib.util.spec_from_file_location('_world_map_registry', path)
    registry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(registry)
    maps = registry.WORLD_MAP_GROUPS if grouped else list(registry.WORLD_MAPS)
    return maps, registry.DEFAULT_WORLD_MAP


def _world_maps():
    return world_map_catalog()[0]


def ground_algorithm_catalog():
    """从地面算法单一登记表读取已登记的规划器与轨迹跟踪器。"""
    import importlib.util
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
    path = os.path.join(root, 'src', 'agc_task', 'agc_task', 'scene_algorithms.py')
    spec = importlib.util.spec_from_file_location('_ground_algorithms_registry', path)
    registry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(registry)
    return registry.ground_algorithm_catalog()


def air_algorithm_catalog():
    """从空中算法单一登记表读取已登记的跟随与控制器算法。"""
    import importlib.util
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
    path = os.path.join(root, 'src', 'agc_task', 'agc_task', 'scene_algorithms.py')
    spec = importlib.util.spec_from_file_location('_air_algorithms_registry', path)
    registry = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(registry)
    return registry.air_algorithm_catalog()


# --------------------------------------------------------------------------------------
# preflight（start 前的阻断性检查）
# --------------------------------------------------------------------------------------

BLOCKING = ('ros', 'ros2', 'workspace', 'sourced', 'toolchain', 'domain', 'residual',
            'ports', 'shm', 'render_accel', 'instance')


def cmd_preflight(args):
    try:
        fidelity, _, _ = resolve_demo_fidelity(args)
    except ValueError as error:
        return common.fail(str(error))
    results = doctor.run_checks(
        # RViz 独立于 Gazebo GUI：headless 下显式开 RViz 时仍按图形客户端预检。
        want_gui=not fidelity['headless'] or bool(fidelity['viz']),
        only=set(BLOCKING),
        gui_render_backend=(getattr(args, 'gui_render_backend', '') or 'auto'),
        allow_software=bool(getattr(args, 'allow_software_render', False)),
    )
    failed = [r for r in results if r['status'] == doctor.FAIL]
    for r in results:
        if r['status'] == doctor.FAIL:
            print('[preflight] %s：%s' % (r['name'], r['detail']), file=sys.stderr)
    if failed:
        lines = []
        for r in failed:
            lines.append('%s：%s' % (r['name'], r['detail']))
            lines.extend('  → %s' % h for h in r['hints'])
        print(common.human_block('启动前检查未通过（未启动任何进程）', lines),
              file=sys.stderr, flush=True)
        return 1
    print('[preflight] OK（%d 项阻断性检查通过）' % len(results), flush=True)
    return 0


# --------------------------------------------------------------------------------------
# doctor
# --------------------------------------------------------------------------------------

def cmd_doctor(args):
    import time
    t0 = time.monotonic()
    results = doctor.run_checks(
        want_gui=not args.headless,
        gui_render_backend=(getattr(args, 'gui_render_backend', '') or 'auto'),
        allow_software=bool(getattr(args, 'allow_software_render', False)),
    )
    elapsed = time.monotonic() - t0
    summary = doctor.render(results, elapsed)
    stamp = common.stamp_dir()
    out_dir = os.path.join(common.DEMO_ROOT, stamp + '-doctor')
    common.ensure_dir(out_dir)
    common.write_json(os.path.join(out_dir, 'doctor.json'), {
        'schema': 'demo-doctor-v1', 'stamp': stamp, 'at': common.now_iso(),
        'elapsed_s': round(elapsed, 3), 'budget_s': doctor.DOCTOR_BUDGET_S,
        'headless': bool(args.headless), 'summary': summary, 'results': results,
    })
    print('[doctor] 证据：%s' % os.path.relpath(out_dir, common.ROOT))
    # 预算硬门：doctor 必须 ≤30 s（超时即判失败并报出耗时）
    if elapsed > doctor.DOCTOR_BUDGET_S:
        print('[doctor] 超预算：%.1f s > %.0f s' % (elapsed, doctor.DOCTOR_BUDGET_S),
              file=sys.stderr)
        return 2
    return 0 if summary['ok'] else 1


# --------------------------------------------------------------------------------------
# start
# --------------------------------------------------------------------------------------

def cmd_start(args):
    import start as start_mod
    try:
        fidelity, fidelity_args, extra = resolve_demo_fidelity(args)
    except ValueError as error:
        return common.fail(str(error))
    backend = fidelity['backend']
    # **空串 = 用户没指定**，必须保持空串往上传（2026-11-11 实测 bug）。
    #
    # 改造前这里把空串折成 `common.DEFAULT_MAP`（yard），于是 `launch_argv` 永远收到
    # 非空值、永远传 `world_map:=yard` —— 场景登记的地图（如 `dense_scene` → `dense_map`）
    # **永远不生效**，而且没有任何提示。实测后果：`--scene dense_scene` 跑在 `yard` 上，
    # 感知帧数 0 而场景名与期望终态看起来都"正常"。
    #
    # 现在空串一路传到底 ⇒ `main.launch.py` 走"场景登记 > 缺省"那两级；
    # 显式给 `--map` 仍然是最高优先级（覆盖场景登记）。
    wmap = (args.map or '').strip()
    _available = _world_maps()
    if wmap and wmap not in _available:
        return common.fail('未知地图：%s' % wmap, ['可用：%s' % ' | '.join(_available)])
    scene = (args.scene or '').strip() or common.DEFAULT_SCENE
    entities = (getattr(args, 'entities', '') or '').strip() or 'all'
    motion = (getattr(args, 'target_motion', '') or '').strip()
    planner = (getattr(args, 'planner', '') or '').strip()
    tracker = (getattr(args, 'trajectory_tracker', '') or '').strip()
    air_follower = (getattr(args, 'air_follower', '') or '').strip()
    air_controller = (getattr(args, 'air_controller', '') or '').strip()
    # 安全层执行开关（ADR-0045 (k)）：'' 缺省 = 不传（沿用 yaml 的 true），保持既有命令行不变。
    try:
        safety_enforce = parse_safety_enforce(getattr(args, 'safety_enforce', ''))
    except ValueError as error:
        return common.fail(str(error), ['可用：on（默认）| off（只判定不执行，评估臂）'])
    if entities not in ('target', 'air', 'all'):
        return common.fail('未知实体组合：%s' % entities, ['可用：target | air | all'])
    if motion and motion not in ('static', 'linear', 'maneuver', 'epicycle', 'irregular'):
        return common.fail('未知目标运动规则：%s' % motion)
    algo_catalog = ground_algorithm_catalog()
    if planner and planner not in algo_catalog['planners']:
        return common.fail(
            '未知地面路径规划算法：%s' % planner,
            ['可用：%s' % ' | '.join(algo_catalog['planners'])])
    if tracker and tracker not in algo_catalog['trajectory_trackers']:
        return common.fail(
            '未知地面轨迹跟踪算法：%s' % tracker,
            ['可用：%s' % ' | '.join(algo_catalog['trajectory_trackers'])])
    air_catalog = air_algorithm_catalog()
    if air_follower and air_follower not in air_catalog['air_followers']:
        return common.fail(
            '未知空中跟随算法：%s' % air_follower,
            ['可用：%s' % ' | '.join(air_catalog['air_followers'])])
    if air_controller and air_controller not in air_catalog['air_controllers']:
        return common.fail(
            '未知空中控制器算法：%s' % air_controller,
            ['可用：%s' % ' | '.join(air_catalog['air_controllers'])])
    if (air_follower or air_controller) and (backend == 'lightweight' or entities == 'target'):
        return common.fail('空中算法参数需要 full 后端且启用己方无人机')
    if backend == 'lightweight' and (entities != 'all' or motion):
        return common.fail('实体子集与显式目标运动需要 full 后端')
    # GUI 渲染后端（ADR-0021(d)）：空 → auto。取值校验交给 gui_render_backend 模块的
    # 配置文件（它 raise ValueError），此处只做早失败，避免把非法值传到 launch 才炸。
    gui_render_backend = (args.gui_render_backend or '').strip() or 'auto'
    if gui_render_backend not in ('auto', 'software'):
        return common.fail('未知 gui_render_backend：%s' % gui_render_backend,
                           ['可用：auto（默认）| software'])

    opts = {
        'headless': fidelity['headless'],
        'viz': fidelity['viz'],
        'fidelity_args': fidelity_args,
        'step_mode': fidelity['step_mode'],
        'backend': backend,
        'map': wmap,
        'scene': scene,
        'entities': entities,
        'target_motion': motion,
        'planner': planner,
        'trajectory_tracker': tracker,
        'air_follower': air_follower,
        'air_controller': air_controller,
        'safety_enforce': safety_enforce,
        'duration': (args.duration or '').strip() or None,
        'gui_render_backend': gui_render_backend,
        'ready_timeout_s': 180.0,
        'start_timeout_s': 90.0,
        'follow_timeout_s': 300.0,
        'dry_run': False,
        'extra': [],
        '_argv': args.argv.split() if args.argv else [],
    }
    for e in extra:
        if e == 'dry-run':
            opts['dry_run'] = True
        elif e.startswith('ready-timeout:'):
            opts['ready_timeout_s'] = float(e.split(':', 1)[1])
        elif e.startswith('spawn-verify-timeout:'):
            # 世界 spawn 门限（**上界，不是延时**）。密障碍地图（dense_map，数百个）
            # 实测 create 连续超时约 50 s 后才恢复应答，agc_car 需 +68 s。
            opts['spawn_verify_timeout_s'] = float(e.split(':', 1)[1])
        elif e.startswith('reset-max-attempts:'):
            # 复位就绪门次数上界（与 reset-timeout 取先到者）
            opts['startup_reset_max_attempts'] = int(e.split(':', 1)[1])
        elif e.startswith('reset-timeout:'):
            # 复位就绪门时间上界（秒）
            opts['startup_reset_timeout_s'] = float(e.split(':', 1)[1])
        elif e.startswith('start-timeout:'):
            opts['start_timeout_s'] = float(e.split(':', 1)[1])
        elif e.startswith('follow-timeout:'):
            opts['follow_timeout_s'] = float(e.split(':', 1)[1])
        elif e == 'blackbox-grids:true':
            opts['blackbox_include_grids'] = True
        elif e == 'task-replay-trace:true':
            opts['task_replay_trace'] = True
        elif e == 'safety-replay-trace:true':
            if backend != 'full':
                return common.fail('--safety-replay-trace 需要 full 后端')
            opts['safety_replay_trace'] = True
        elif e.startswith('blackbox:'):
            opts['blackbox_mode'] = e.split(':', 1)[1].strip()
        elif e.startswith('blackbox-window:'):
            opts['blackbox_window_s'] = float(e.split(':', 1)[1])
        elif e == 'escape':
            if motion:
                return common.fail('--escape 和 --target-motion 只能指定一个')
            # 目标逃逸：只由显式参数触发，默认 static 语义不变。
            # `target_motion:=epicycle` 走 ADR-0031 的漂移轨道（参数由
            # composition.apply_target_motion_override 配置文件补齐 radius_m=1.8 等）；
            # `goal_follow_target:=true` 让任务目标跟随感知目标——否则 s04 的固定 goal
            # 在目标漂移后恒 RANGE_EXCEEDED（d_track=3.0），必然 TIMEOUT。
            # 两者都是既有 launch 参数（数值 / 任务语义），不新增路线分支。
            opts['extra'].append('target_motion:=epicycle')
            opts['extra'].append('goal_follow_target:=true')
        else:
            opts['extra'].append(e)
    if opts['duration']:
        try:
            duration = float(opts['duration'])
            if not math.isfinite(duration) or duration <= 0:
                raise ValueError
        except ValueError:
            return common.fail('--duration 需要有限的正秒数：%r' % opts['duration'],
                               ['例：./run_demo.sh --duration 120'])

    # 横幅：**必须**如实打出观测指向臂（实际由场景覆盖决定，不是 CLI 传入）
    print('=' * 74)
    print('[run_demo] AGC · 后端=%s 地图=%s 配置=%s 实体=%s 形态=%s'
          % (backend, wmap or '(场景登记)', scene, entities,
             'headless' if opts['headless'] else 'GUI'))
    print('[run_demo] RViz：%s（无头默认关闭，可用 --viz 开启）' %
          ('启用' if start_mod.viz_enabled(opts['headless'], opts.get('viz')) else '关闭'))
    if backend == 'full' and entities != 'target':
        print('[run_demo] 观测偏航由运行配置决定，生效值写入 scene_manifest.json')
    print('[run_demo] 停止：Ctrl-C 或另一个终端 ./run_demo.sh stop')
    print('=' * 74, flush=True)

    import rclpy
    rclpy.init()
    try:
        run = start_mod.DemoRun(opts)
        return run.run()
    finally:
        try:
            rclpy.shutdown()
        except Exception:      # noqa: BLE001
            pass


# --------------------------------------------------------------------------------------
# main
# --------------------------------------------------------------------------------------

def _add_fidelity_options(parser):
    parser.add_argument('--headless', nargs='?', const='1', default=None, choices=['', '0', '1'])
    parser.add_argument('--gui', action='store_const', dest='headless', const='0')
    parser.add_argument('--backend', default='')
    parser.add_argument('--entities', default='')
    for key in _FIDELITY_OPTIONS:
        cli = '--' + key.replace('_', '-')
        if key in ('viz', 'enable_nadir_seg'):
            parser.add_argument(cli, nargs='?', const='true')
        else:
            parser.add_argument(cli)
    parser.add_argument('--no-viz', dest='viz', action='store_const', const='false')
    parser.add_argument('extra', nargs='*')


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    ap = argparse.ArgumentParser(add_help=True)
    sub = ap.add_subparsers(dest='cmd', required=True)

    p = sub.add_parser('doctor')
    p.add_argument('--headless', action='store_true')
    p.add_argument('--gui-render-backend', default='auto')
    p.add_argument('--allow-software-render', action='store_true')
    p.set_defaults(fn=cmd_doctor)

    p = sub.add_parser('preflight')
    _add_fidelity_options(p)
    p.add_argument('--gui-render-backend', default='auto')
    p.add_argument('--allow-software-render', action='store_true')
    p.set_defaults(fn=cmd_preflight)

    p = sub.add_parser('start')
    _add_fidelity_options(p)
    p.add_argument('--map', default='')
    p.add_argument('--scene', default='')
    p.add_argument('--duration', default='')
    p.add_argument('--target-motion', default='')
    p.add_argument('--planner', default='')
    p.add_argument('--trajectory-tracker', default='')
    p.add_argument('--air-follower', default='')
    p.add_argument('--air-controller', default='')
    p.add_argument('--safety-enforce', default='',
                   help='安全层执行开关：on/off（off = 只判定不执行，评估臂，不可部署）')
    p.add_argument('--gui-render-backend', default='')
    p.add_argument('--argv', default='')
    p.set_defaults(fn=cmd_start)

    sub.add_parser('status').set_defaults(fn=lambda a: _status())

    sub.add_parser('stop').set_defaults(fn=lambda a: _stop())

    p = sub.add_parser('compare')
    p.add_argument('dirs', nargs='*')
    p.add_argument('--allow-legacy-summary', action='store_true', help='显式比较两份历史无版本摘要')
    p.set_defaults(fn=lambda a: _compare(a.dirs, allow_legacy=a.allow_legacy_summary))

    args = ap.parse_args(argv)

    if args.cmd in ('start', 'preflight'):
        args.headless = None if args.headless in ('', None) else args.headless == '1'
    return args.fn(args)


def _status():
    import stop as stop_mod
    return stop_mod.status()


def _stop():
    import stop as stop_mod
    return stop_mod.stop()


def _compare(dirs, *, allow_legacy=False):
    import compare as cmp_mod
    if len(dirs) < 2:
        return common.fail('compare 需要两个 run 目录',
                           ['./run_demo.sh compare experiments/demo/<gui> experiments/demo/<headless>'])
    return cmp_mod.main(['compare', *dirs, *(['--allow-legacy-summary'] if allow_legacy else [])])


if __name__ == '__main__':
    sys.exit(main())
