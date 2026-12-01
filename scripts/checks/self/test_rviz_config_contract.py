"""agc_demo.rviz 的静态交互与可视化契约（L2，不启 RViz）。

RViz 科研级视觉重构的离线契约：
  * 六组：World / Map / Planning / Vehicles / Sensing / Evidence，默认开关按层级；
  * `rviz_default_plugins/Odometry` **整体删除**（历史姿态/车头箭头的最可信来源），
    Axes / TF / RobotModel 即使保留也必须默认关；
  * 浅灰底 + 高对比活动路径 + 低对比静态层；颜色只在 .rviz 与 viz_markers 各自的
    单一维护点出现，不两处复制。
"""

from __future__ import annotations

import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
RVIZ = os.path.join(ROOT, 'src', 'agc_task', 'config', 'agc_demo.rviz')

GROUPS = ['World / Frame', 'Map / Risk', 'Planning', 'Vehicles', 'Sensing', 'Evidence / Debug']


def _load():
    with open(RVIZ, encoding='utf-8') as f:
        return yaml.safe_load(f)


def _displays(vm):
    out = []
    for item in vm.get('Displays') or []:
        out.append(item)
        if item.get('Class') == 'rviz_common/Group':
            out.extend(item.get('Displays') or [])
    return out


def _group(vm, name):
    for d in vm['Displays']:
        if d.get('Class') == 'rviz_common/Group' and d.get('Name') == name:
            return d
    raise AssertionError('缺少显示分组：%s' % name)


def _rgb(text):
    """`.rviz` 的 color 是 RViz 原生 `r; g; b` 标量（不是 YAML 序列）。"""
    return [int(x) for x in str(text).split(';')]


def test_tools_are_registered_for_view_interaction():
    vm = _load()['Visualization Manager']
    tools = vm.get('Tools') or []
    classes = [t['Class'] for t in tools]
    assert 'rviz_default_plugins/Interact' in classes
    assert 'rviz_default_plugins/MoveCamera' in classes
    assert 'rviz_default_plugins/Select' in classes
    assert all(c.startswith('rviz_default_plugins/') for c in classes)


def test_visualization_layers_have_safe_defaults():
    vm = _load()['Visualization Manager']
    displays = _displays(vm)
    by_topic = [d for d in displays if d.get('Topic', {}).get('Value')]

    planning = [d for d in by_topic if d['Topic']['Value'] == '/agc/map']
    evidence = [d for d in by_topic if d['Topic']['Value'] == '/agc/map/evidence']
    markers = [d for d in by_topic if d['Topic']['Value'] == '/agc/viz/markers']
    static = [d for d in by_topic if d['Topic']['Value'] == '/agc/viz/markers/static']
    assert len(planning) == 1 and planning[0]['Enabled'] is True
    assert len(evidence) == 1 and evidence[0]['Enabled'] is False
    assert len(markers) == 1 and markers[0]['Enabled'] is True
    # 障碍物：默认**开**的半透明层，勾选即开关（可视化只读，不影响规划/安全）。
    assert len(static) == 1 and static[0]['Enabled'] is True
    # 同一 topic 只能有一个 display，且归属 Map / Risk（不得再在 Evidence 组放一份）。
    grouped = [g['Name'] for g in vm['Displays']
               if g.get('Class') == 'rviz_common/Group'
               and any(d.get('Topic', {}).get('Value') == '/agc/viz/markers/static'
                       for d in (g.get('Displays') or []))]
    assert grouped == ['Map / Risk'], '障碍物 display 必须只在 Map / Risk：%r' % grouped
    assert planning[0]['Color Scheme'].lower() != 'rainbow'
    assert 0.0 < planning[0]['Alpha'] < 0.85
    assert evidence[0]['Alpha'] < planning[0]['Alpha']
    assert all('/agc/map/obstacles' not in str(d) for d in displays)


def test_no_odometry_display_and_no_enabled_debug_gizmos():
    """Odometry 整条 display 删除；Axes/TF/RobotModel 不得默认开。

    `Keep: 200` 的 Odometry 既保留历史姿态（轨迹残影）又画方向指示；车辆轨迹
    只由 `viz_markers` 的 `car_path` 承担，方向只由真实 mesh pose / TF 表达。
    """
    vm = _load()['Visualization Manager']
    displays = _displays(vm)
    assert not [d for d in displays if str(d.get('Class', '')).endswith('/Odometry')], (
        'Odometry display 必须整体删除（默认 preset 不得再启用车头箭头/姿态残影）')
    for cls in ('Axes', 'TF', 'RobotModel'):
        hits = [d for d in displays if str(d.get('Class', '')).endswith('/' + cls)]
        assert all(d.get('Enabled') is False for d in hits), (
            '%s 若保留必须默认关闭（单独 debug 组）' % cls)
    # 箭头类 marker 只在 viz_markers 侧守护；这里守住"没有 Pose 风格箭头 display"。
    assert not [d for d in displays if str(d.get('Class', '')).endswith('/Pose')]


def test_globals_groups_and_views_are_parseable():
    vm = _load()['Visualization Manager']
    assert vm['Global Options']['Fixed Frame'] == 'agc_world'
    assert vm['Views']['Current']['Class'] == 'rviz_default_plugins/Orbit'
    displays = _displays(vm)
    assert len(displays) >= 11
    groups = [d.get('Name') for d in vm['Displays'] if d.get('Class') == 'rviz_common/Group']
    assert groups == GROUPS, '分组必须为固定的六层：%r' % groups
    # 证据层折叠在 Evidence / Debug 里，默认关闭；主图层默认开。
    assert _group(vm, 'Evidence / Debug')['Enabled'] is False
    assert _group(vm, 'Map / Risk')['Enabled'] is True
    assert _group(vm, 'Planning')['Enabled'] is True
    # 浅灰底（#EEF1F4）：候选值，审图起点而非已批准参数。
    assert all(c >= 200 for c in _rgb(vm['Global Options']['Background Color']))
    saved = vm['Views'].get('Saved') or []
    assert len(saved) == 3
    names = {v.get('Name') for v in saved}
    assert {'正俯视（北朝上）', '斜视 3/4', '近景跟随车'} <= names


def test_path_semantics_use_native_layers_not_duplicated_palette():
    """活动路径 #005DB8 只在 .rviz；Marker 色值只在 viz_markers（不两处复制）。"""
    vm = _load()['Visualization Manager']
    paths = [d for d in _displays(vm)
             if d.get('Class') == 'rviz_default_plugins/Path'
             and d.get('Topic', {}).get('Value') == '/agc/ground/path']
    assert len(paths) == 1 and paths[0]['Enabled'] is True
    p = paths[0]
    assert _rgb(p['Color']) == [0, 93, 184], '活动路径色候选 #005DB8'
    assert p['Line Width'] >= 0.15, '活动路径须比历史轨迹粗（线宽是第二通道）'
    assert p['Pose Style'] == 'None', '路径上不得画 pose 箭头'
    assert p['Line Style'] == 'Lines'
