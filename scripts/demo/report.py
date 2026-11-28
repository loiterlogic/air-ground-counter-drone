"""Render the saved result of a single demo run."""

import os


def workbench_metrics(result):
    if result.get('task_applicable') is False:
        observe = (result.get('phases') or {}).get('observe') or {}
        return (('观察时长', observe.get('wall_s'), 's'),
                ('运动起始相位编号', result.get('validation_epoch'), ''),
                ('安全层不可行率', None, ''), ('复位失败率', None, ''))
    summary = result.get('summary') or {}
    motion = summary.get('ground_motion_metrics') or {}
    lateral = motion.get('lateral_error_m') or {}
    plan = (result.get('workbench_modules') or {}).get('planner') or {}
    return (
        ('运行时长', summary.get('duration_s'), 's'),
        ('碰撞次数', summary.get('collision_count'), ''),
        ('最近一次规划耗时', plan.get('plan_wall_ms'), 'ms'),
        ('规划失败次数', motion.get('planner_failed_attempts'), ''),
        ('地面横向误差 P95', lateral.get('p95'), 'm'),
        ('横向误差样本数', lateral.get('n'), ''),
        ('安全层不可行率', summary.get('shield_infeasible_rate'), ''),
        ('复位失败率', summary.get('reset_failure_rate'), ''),
    )


def _fmt_num(value, digits=1, unit=''):
    if value is None:
        return '未采集'
    text = f'{float(value):.{digits}f}'
    return f'{text} {unit}'.strip()


def _fmt_stats(stats, digits=1, unit=''):
    if not isinstance(stats, dict) or not stats.get('n'):
        return '未采集'
    parts = [f'mean {_fmt_num(stats.get("mean"), digits, unit)}']
    if stats.get('p50') is not None:
        parts.append(f'p50 {_fmt_num(stats.get("p50"), digits, unit)}')
    if stats.get('p95') is not None:
        parts.append(f'p95 {_fmt_num(stats.get("p95"), digits, unit)}')
    if stats.get('p99') is not None:
        parts.append(f'p99 {_fmt_num(stats.get("p99"), digits, unit)}')
    if stats.get('max') is not None:
        parts.append(f'max {_fmt_num(stats.get("max"), digits, unit)}')
    return ' / '.join(parts)


def _resource_lines(rm):
    if not isinstance(rm, dict):
        return []
    host = rm.get('host') or {}
    gpu = rm.get('gpu') or {}
    pgid = rm.get('sim_pgid') or {}
    perc = rm.get('perception_timing') or {}
    nadir = perc.get('nadir_projection') or {}
    map_t = perc.get('map_adapter') or {}
    lines = ['', '## 算力余量与感知耗时', '', '| 指标 | 值 |', '|---|---|']
    lines.append('| 采样数 / 周期 | `%s` 拍（`%s` s） |' % (
        rm.get('samples', 0), rm.get('sample_period_s', '-')))
    lines.append('| 整机 CPU（%s 逻辑核） | %s |' % (
        host.get('cpu_cores', '-'), _fmt_stats(host.get('cpu_pct'), 1, '%')))
    mem_used = host.get('mem_used_mb') or {}
    mem_total = host.get('mem_total_mb')
    if mem_used.get('n'):
        lines.append('| 整机内存 | mean %s / max %s（总计 %s） |' % (
            _fmt_num(mem_used.get('mean'), 0, 'MiB'),
            _fmt_num(mem_used.get('max'), 0, 'MiB'),
            _fmt_num(mem_total, 0, 'MiB')))
    if gpu.get('available'):
        g_mem = gpu.get('mem_used_mb') or {}
        lines.append('| GPU（%s） | 利用率 %s；显存 mean %s / max %s（总计 %s） |' % (
            gpu.get('name') or gpu.get('source') or 'GPU',
            _fmt_stats(gpu.get('util_pct'), 1, '%'),
            _fmt_num(g_mem.get('mean'), 0, 'MiB'),
            _fmt_num(g_mem.get('max'), 0, 'MiB'),
            _fmt_num(gpu.get('mem_total_mb'), 0, 'MiB')))
    else:
        lines.append('| GPU | 不可用（`%s`） |' % (gpu.get('source') or 'unavailable'))
    lines.append('| 仿真进程组总 CPU（100%%=1核） | %s（占整机 %s） |' % (
        _fmt_stats(pgid.get('cpu_pct_1core'), 1, '%'),
        _fmt_stats(pgid.get('cpu_pct_host'), 1, '%')))
    lines.append('| 仿真进程组峰值 RSS | %s |' % _fmt_num(pgid.get('rss_mb_max'), 1, 'MiB'))
    if nadir.get('frames'):
        lines.append(
            '| `nadir_projection` 单帧耗时（%d 帧，预算 %s） | %s；超预算 `%d` 帧；p95 余量 %s |' % (
                int(nadir['frames']),
                _fmt_num(nadir.get('budget_ms'), 0, 'ms'),
                _fmt_stats(nadir.get('frame_wall_ms'), 2, 'ms'),
                int(nadir.get('over_budget_frames') or 0),
                _fmt_num(nadir.get('headroom_pct_at_p95'), 1, '%')))
    else:
        lines.append('| `nadir_projection` 单帧耗时 | 未采集（0 帧） |')
    if map_t.get('ticks'):
        lines.append('| `map_adapter` 单拍耗时（%d 拍） | total %s（rebuild %s / publish %s） |' % (
            int(map_t['ticks']),
            _fmt_stats(map_t.get('total_ms'), 2, 'ms'),
            _fmt_stats(map_t.get('rebuild_ms'), 2, 'ms'),
            _fmt_stats(map_t.get('publish_ms'), 2, 'ms')))
    nodes = rm.get('nodes') or []
    if nodes:
        lines += ['', '### 各节点 CPU 占用（100% = 1 核，按均值降序）', '',
                  '| 节点 / 进程 | CPU mean | CPU p95 | CPU max | 峰值 RSS | 采样拍数 |',
                  '|---|---:|---:|---:|---:|---:|']
        for n in nodes:
            lines.append('| `%s` | %s | %s | %s | %s | %s |' % (
                n.get('name', '?'),
                _fmt_num(n.get('cpu_pct_mean'), 1, '%'),
                _fmt_num(n.get('cpu_pct_p95'), 1, '%'),
                _fmt_num(n.get('cpu_pct_max'), 1, '%'),
                _fmt_num(n.get('rss_mb_max'), 1, 'MiB'),
                n.get('samples', 0)))
    return lines


def write_report(r, code):
    subset = r.get('task_applicable') is False
    runtime = r.get('runtime') or {}
    lines = ['# run_demo 演示结果 · %s' % r['stamp'], '',
             '- 退出码：`%d`' % code,
             '- 形态：`%s` · 后端：`%s` · 场景：`%s` · 地图：`%s` · seed `%d`' % (
                 r['mode'], r.get('backend'), r.get('scene'), r.get('world_map'),
                 r.get('seed')),
             '- 实体组合：`%s` · 目标运动：`%s`' % (
                 r.get('entities', 'all'), r.get('target_motion') or '未记录'),
             '- 地面路径规划：`%s` · 地面轨迹跟踪：`%s`' % (
                 runtime.get('planner') or ('不适用' if subset else '未记录'),
                 runtime.get('trajectory_tracker') or ('不适用' if subset else '未记录')),
             '- 观测偏航：`%s`' % (r.get('observe_yaw_mode') or '未记录'),
             '- 任务终态：不适用（实体子集验证）' if subset else
             '- 终态：`%s` / `%s`（期望 `%s`）' % (
                 r.get('terminal_state'), r.get('terminal_reason_code') or '-',
                 r.get('expected_terminal')),
             '- 退出原因：`%s`' % (r.get('exit_reason') or '-'),
             '', '## 启动命令', '', '```bash', ' '.join(r.get('launch_argv') or []),
             '```', '']
    if r.get('summary'):
        s = r['summary']
        lines += ['## summary 关键字段', '', '| 字段 | 值 |', '|---|---|']
        for k in ('run_id', 'terminal_state', 'terminal_reason_code', 'duration_s',
                  'sim_start_s', 'sim_end_s', 'rtf', 'reset_failed', 'reset_retries',
                  'shield_infeasible_rate', 'reset_failure_rate', 'odom_valid_ratio',
                  'cmd_vel_rate_hz', 'collision_count'):
            if k in s:
                lines.append('| `%s` | `%s` |' % (k, s[k]))
        vis = (s.get('visibility_metrics') or {})
        if vis:
            lines.append('| `visibility_rate` | `%s`（%s/%s tick） |' % (
                vis.get('visibility_rate'), vis.get('ticks_visible'), vis.get('ticks_total')))
        lines += _resource_lines(s.get('resource_metrics'))
    if 'workbench_modules' in r or subset:
        lines += ['', '## 本次模块指标', '', '| 指标 | 值 |', '|---|---|']
        for name, value, unit in workbench_metrics(r):
            if value is None:
                display = '不适用' if subset and name in ('安全层不可行率', '复位失败率') else '未采集'
            else:
                display = f'{value} {unit}'.strip()
            lines.append(f'| {name} | {display} |')
    # 呈现层产物索引（人读件；机器可读件仍是 summary.json）
    tl = r.get('timeline') or {}
    pn = r.get('panel') or {}
    ex = r.get('terminal_explanation') or {}
    if tl or pn or ex:
        lines += ['', '## 可观测产物', '']
        if tl:
            lines.append('- `timeline.txt`：关键节点 **%s** 个（状态跳变 %s + 生命周期 %s，'
                         '判据 ≥%s）' % (tl.get('key_nodes'), tl.get('state_nodes'),
                                        tl.get('lifecycle_nodes'), tl.get('min_required')))
        if pn:
            lines.append('- `panel.txt`：2 Hz 面板快照，节拍渲染 **%s** 帧（外观 `%s`，'
                         '单行 %s 行）' % (pn.get('renders'), pn.get('mode'), pn.get('lines')))
        if ex and not ex.get('error'):
            fields = ex.get('fields') or {}
            lines.append('- `terminal_explanation.txt`：判定说明（阈值源 `%s`，'
                         '终态 `%s`）' % (
                             os.path.basename(str(fields.get('threshold_source') or '（缺失）')),
                             fields.get('terminal_state')))
        elif ex.get('error'):
            lines.append('- `terminal_explanation.txt`：**生成失败** `%s`' % ex['error'])
    ev = r.get('evidence') or {}
    if ev:
        lines += ['', '## 证据', '']
        for k, v in ev.items():
            if isinstance(v, dict):
                lines.append('- `%s`: %s' % (k, {kk: vv for kk, vv in v.items()
                                                if kk in ('status', 'ok', 'note', 'path')}))
        lines.append('')
        lines.append('详见 `evidence/` 目录（原始输出未改写）。')
    path = os.path.join(r['run_dir'], 'result.md')
    pending = f'{path}.tmp.{os.getpid()}'
    with open(pending, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')
    os.replace(pending, path)
    return path
