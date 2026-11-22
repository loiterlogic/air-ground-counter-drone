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
