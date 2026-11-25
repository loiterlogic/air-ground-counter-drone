"""工作台的**模块诊断子页**：离线回归，不启仿真、不起服务。

守护四件事：

1. **四模块各有一页**：`index.html` 的页签与面板一一对应（`aria-controls` 指到真实 id），
   且默认只选中一个页签。
2. **后端不再挑字段**：`workbench_status` 把诊断 JSON 的**全部**字段写进 `status.json`
   （嵌套块与数组折成可读文本，非有限浮点丢弃），这样"展开全部指标"才有内容。
3. **主要指标是前端口径**：`MODULE_PRIMARY` 里每个键都能在对应模块的诊断里出现，
   否则"默认显示的主要指标"会永远空着。
4. **展开区包含全部指标**：`allKeysOf` 必须把主要指标也包含进去（否则"全部"名不副实）。

运行：
  python3 -m pytest scripts/checks/self/test_workbench_modules.py -q
"""

import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
DEMO = os.path.join(ROOT, 'scripts', 'demo')
UI = os.path.join(ROOT, 'workbench_ui')
sys.path.insert(0, DEMO)

import workbench_status as ws   # noqa: E402


def _html():
    return open(os.path.join(UI, 'index.html'), encoding='utf-8').read()


def _js():
    return open(os.path.join(UI, 'workbench.js'), encoding='utf-8').read()


# --------------------------------------------------------------------------------------
# 1. 页签与面板
# --------------------------------------------------------------------------------------

def test_every_module_has_tab_and_panel():
    html = _html()
    for name in ws.DIAGNOSTICS.keys() | {'map'}:
        assert f'data-module-tab="{name}"' in html, f'{name} 缺少页签'
        assert f'id="panel-{name}"' in html, f'{name} 缺少面板'
        assert f'aria-controls="panel-{name}"' in html, f'{name} 页签未指向面板'
        assert f'aria-labelledby="tab-{name}"' in html, f'{name} 面板未标注页签'


def test_exactly_one_tab_selected_initially():
    html = _html()
    assert html.count('aria-selected="true"') == 1, '页签必须恰好有一个默认选中'
    assert html.count('aria-selected="false"') == 3


def test_each_panel_has_primary_all_and_expander():
    html = _html()
    for name in ('map', 'planner', 'tracking', 'safety'):
        panel = re.search(rf'<article[^>]*data-module="{name}".*?</article>', html, re.S)
        assert panel, f'{name} 面板缺失'
        body = panel.group(0)
        assert 'fields-primary' in body, f'{name} 缺少主要指标容器'
        assert f'id="fields-{name}-all"' in body, f'{name} 缺少全部指标容器'
        assert 'class="expander"' in body, f'{name} 缺少展开按钮'
        assert 'aria-expanded="false"' in body, f'{name} 展开按钮初值必须为收起'


def test_default_panel_visible_others_hidden():
    html = _html()
    first = re.search(r'<article[^>]*data-module="map"', html)
    assert first and 'hidden' not in first.group(0), '默认页签对应的面板必须可见'
    for name in ('planner', 'tracking', 'safety'):
        tag = re.search(rf'<article[^>]*data-module="{name}"[^>]*>', html)
        assert tag and ' hidden' in tag.group(0), f'{name} 初始必须收起'


# --------------------------------------------------------------------------------------
# 2. 后端字段透传
# --------------------------------------------------------------------------------------

def _app(tmp_path):
    return ws.WorkbenchStatus(str(tmp_path / 'status.json'),
                              {'run_dir': str(tmp_path), 'run_id': 'r1', 'entities': 'all'})


def test_nested_and_list_fields_become_readable(tmp_path):
    app = _app(tmp_path)
    app.record_json('safety', json.dumps({
        'state': 'SLOW', 'd_min_cell': [3, 4],
        'params': {'d_emergency': 1.0, 'a_brake': 2.0}}))
    values = app.samples['safety'][1]
    assert values['d_min_cell'] == '[3, 4]'
    assert 'd_emergency=1.0' in values['params']


def test_non_finite_numbers_are_dropped(tmp_path):
    app = _app(tmp_path)
    app.record_json('safety', json.dumps({'state': 'SLOW', 'clearance_min_m':
                                          float('inf'), 'v_out': 0.4}))
    values = app.samples['safety'][1]
    assert 'clearance_min_m' not in values, 'inf 不能以 NaN/inf 进 status.json'
    assert values['v_out'] == 0.4


def test_all_keys_are_forwarded_regardless_of_schema(tmp_path):
    """新增诊断字段不需要改服务端（挑字段等于把展示口径埋进后端）。"""
    app = _app(tmp_path)
    app.record_json('planner', json.dumps({'success': True, 'brand_new_metric': 1.5}))
    assert app.samples['planner'][1]['brand_new_metric'] == 1.5


def test_map_subtopics_merge_instead_of_overwriting(tmp_path):
    """/agc/map/valid 与 /agc/map/update_seq 是不同话题：必须并进同一帧。"""
    app = _app(tmp_path)
    app.record_seq('map', {'valid': True})
    app.record_seq('map', {'update_seq': 7})
    values = app.samples['map'][1]
    assert values == {'valid': True, 'update_seq': 7}


# --------------------------------------------------------------------------------------
# 3. 前端主要指标
# --------------------------------------------------------------------------------------

def _primary_block():
    js = _js()
    match = re.search(r'const MODULE_PRIMARY = \{(.*?)\n\};', js, re.S)
    assert match, 'MODULE_PRIMARY 必须存在'
    out = {}
    for name, body in re.findall(r"(\w+): \[(.*?)\]", match.group(1), re.S):
        out[name] = re.findall(r"'([^']+)'", body)
    return out


def test_primary_keys_exist_in_status_fields():
    """主要指标必须是后端真会发的键，否则默认页永远空着。"""
    known = {
        'map': {'valid', 'update_seq', 'version_hash', 'age_s'},
        'planner': {'success', 'failure', 'path_revision', 'plan_wall_ms', 'path_length_m'},
        'tracking': {'state', 'action', 'classification', 'inputs_trusted'},
        'safety': {'state', 'reason', 'enforce', 'enforced'},
    }
    primary = _primary_block()
    assert set(primary) == set(known), '四个模块都必须登记主要指标'
    for name, keys in primary.items():
        assert keys, f'{name} 主要指标不能为空'
        assert set(keys) <= known[name], f'{name} 出现未知字段：{set(keys) - known[name]}'


def test_expand_lists_everything_including_primary():
    js = _js()
    assert 'function allKeysOf' in js
    # 展开区 = 主要（排前）+ 其余；只要不是"只列其余"。
    assert 'const rest = Object.keys(data).filter(key => !primary.includes(key));' in js
    assert 'return [...primary, ...rest];' in js


def test_expander_reports_count_and_state():
    js = _js()
    assert '展开全部指标（' in js and '收起全部指标（' in js
    assert "setAttribute('aria-expanded'" in js


def test_tabs_are_keyboard_operable():
    js = _js()
    for key in ('ArrowRight', 'ArrowLeft', 'Home', 'End'):
        assert key in js, f'页签必须支持 {key} 键（WAI-ARIA tabs）'
    assert 'selectModule' in js


# --------------------------------------------------------------------------------------
# 4. 严重度是**状态量**：有问题变红（danger），恢复后自己变回
# --------------------------------------------------------------------------------------

import shutil    # noqa: E402
import subprocess    # noqa: E402
import tempfile    # noqa: E402

import pytest    # noqa: E402

SCRIPT = os.path.join(UI, 'workbench.js')

DOM_STUB = r"""
'use strict';
class Node {
  constructor(tag) {
    this.tagName = (tag || 'div').toUpperCase();
    this.children = [];
    this.dataset = {};
    this.style = {};
    this.attrs = {};
    this.listeners = {};
    this.hidden = false;
    this.disabled = false;
    this.className = '';
    this.id = '';
    this._text = '';
    this.value = '';
    this.elements = {namedItem: () => ({value: 'headless'})};
  }
  get firstElementChild() { return this.children[0] || null; }
  get lastElementChild() { return this.children[this.children.length - 1] || null; }
  get textContent() { return this._text; }
  set textContent(text) { this._text = String(text); this.children = []; }
  append(...nodes) { for (const n of nodes) this.children.push(n); }
  replaceChildren(...nodes) { this.children = nodes.slice(); }
  remove() {}
  setAttribute(name, value) { this.attrs[name] = String(value); }
  getAttribute(name) { return this.attrs[name]; }
  addEventListener(type, fn) { (this.listeners[type] ||= []).push(fn); }
  closest(selector) { return matches(this, selector) ? this : null; }
  querySelector(selector) {
    const walk = node => {
      for (const child of node.children) {
        if (matches(child, selector)) return child;
        const hit = walk(child);
        if (hit) return hit;
      }
      return null;
    };
    return walk(this);
  }
  querySelectorAll() { return []; }
}
function matches(node, selector) {
  if (selector.startsWith('.')) return node.className.split(/\s+/).includes(selector.slice(1));
  if (selector.startsWith('#')) return node.id === selector.slice(1);
  return node.tagName === selector.toUpperCase();
}
const nodes = new Map();
const bySelector = new Map();
const document = {
  getElementById(id) {
    if (!nodes.has(id)) { const el = new Node('div'); el.id = id; nodes.set(id, el); }
    return nodes.get(id);
  },
  createElement(tag) { return new Node(tag); },
  querySelector(selector) {
    // 页签查询必须命中真实节点：红点挂在页签上，返回哑节点会让它永远缺失。
    const tab = /^\[data-module-tab="(.+)"\]$/.exec(selector);
    if (tab) return tabs.find(node => node.dataset.moduleTab === tab[1]) || null;
    if (!bySelector.has(selector)) bySelector.set(selector, new Node('div'));
    return bySelector.get(selector);
  },
  querySelectorAll(selector) {
    return MODULES[selector] || [];
  },
  body: new Node('body'),
};
// 四个面板：每个都带 .fields-primary / .fields-all / .expander 子节点。
const MODULES = {};
const panels = [];
const tabs = [];
for (const name of ['map', 'planner', 'tracking', 'safety']) {
  const panel = new Node('article');
  panel.dataset.module = name;
  for (const cls of ['algorithm', 'readout', 'fields-primary', 'fields-all', 'expander']) {
    const child = new Node('div');
    child.className = cls;
    if (cls === 'fields-all') child.id = 'fields-' + name + '-all';
    panel.append(child);
  }
  const state = new Node('p');
  state.className = 'module-state';
  panel.querySelector('.readout').append(state);
  const detail = new Node('p');
  detail.className = 'detail';
  panel.querySelector('.readout').append(detail);
  panels.push(panel);
  const tab = new Node('button');
  tab.dataset.moduleTab = name;
  tabs.push(tab);
}
MODULES['[data-module]'] = panels;
MODULES['[data-module-tab]'] = tabs;
MODULES['.module-panel'] = panels;
MODULES['[data-phase]'] = [];
const navigator = {clipboard: {writeText: async () => {}}};
const fetch = async () => { throw new Error('offline'); };
const setTimeout = () => 0;
const console = {log() {}, warn() {}, error() {}};
"""

RUNNER = r"""
const fs = require('fs');
const vm = require('vm');
const [scriptPath, stubPath] = process.argv.slice(2);
const context = vm.createContext({});
vm.runInContext(fs.readFileSync(stubPath, 'utf8'), context);
vm.runInContext(fs.readFileSync(scriptPath, 'utf8'), context, {filename: scriptPath});

const probe = `
options = {target_motions: {}, entities: {}, maps: {}, scenes: {}, planners: {},
  trajectory_trackers: {}, safety_modes: {}, default_scene: 'custom', algorithms: {}};
update({active: true, stage: 'running', task: null, terminal: null, terminal_reason: '',
  config: {scene: 'custom', map: 'yard', target_motion: 'static', entities: 'all',
    planner: 'hybrid_astar', trajectory_tracker: 'onboard', safety_mode: 'enforce',
    mode: 'headless'},
  run_id: 'r1', metrics: [], task_age_s: 0,
  pending: [], exit_code: 0, speed: null,
  modules: {
    safety: {state: 'SLOW', reason: 'd_corridor', enforce: true, enforced: true,
             v_out: 0.4, d_min_m: 1.2, swept_cells: 88, params: 'a=1'},
    planner: {success: true, failure: 'none', path_revision: 3, plan_wall_ms: 41.5,
              path_length_m: 12.4},
  }});
const panel = name => MODULES['[data-module]'].find(p => p.dataset.module === name);
const safety = panel('safety');
const primary = safety.querySelector('.fields-primary');
const all = safety.querySelector('.fields-all');
const expander = safety.querySelector('.expander');
const read = dl => [...dl.children].map(r => [r.children[0].textContent, r.children[1].textContent]);

// 1) 主要指标：只有登记的四项（state / reason / enforce / enforced），不含 v_out。
if (primary.hidden) throw new Error('主要指标区被隐藏');
const labels = read(primary).map(p => p[0]);
if (labels.length !== 4) throw new Error('主要指标应有 4 项，实际 ' + JSON.stringify(labels));
if (read(primary).some(([, v]) => v === '0.4')) throw new Error('v_out 不该出现在主要指标里');
if (all.hidden !== true) throw new Error('默认必须收起全部指标');
if (!expander.textContent.includes('展开全部指标')) throw new Error('展开按钮文案不对');
const total = Object.keys(state.modules.safety).length;

// 2) 展开后：全部字段（含主要那几项）都在，按钮变「收起」。
expandedModules.add('safety');
render();
if (all.hidden) throw new Error('展开后全部指标必须可见');
if (read(all).length !== total) throw new Error('全部指标应 ' + total + ' 项，实际 ' + read(all).length);
if (!expander.textContent.includes('收起全部指标')) throw new Error('收起文案不对');

// 3) 状态行：观察臂必须说「命令未改写」，不能把判定读成已停车。
expandedModules.delete('safety');
render();
const stateLine = safety.querySelector('.module-state').textContent;

// 4) 页签切换：切到 planner 后该面板可见、其余收起。
selectModule('planner', false);
if (panel('planner').hidden) throw new Error('planner 面板应可见');
if (!panel('safety').hidden) throw new Error('切换后 safety 面板应收起');
const plannerText = read(panel('planner').querySelector('.fields-primary'))
  .map(p => p[0] + '=' + p[1]).join('|');

// 5) 严重度：有问题时状态行 danger + 页签挂红点；恢复后两者都自动消失。
const tone = () => panel('safety').querySelector('.module-state').dataset.tone;
const dot = () => tabs.find(t => t.dataset.moduleTab === 'safety').dataset.severity;
if (tone() !== 'danger') throw new Error('SLOW 必须标红，实际 ' + tone());
if (dot() !== 'problem') throw new Error('页签红点缺失');
state.modules.safety.state = 'PASS';
state.modules.safety.reason = '';
update(state);
if (tone() !== 'good') throw new Error('恢复 PASS 后应变回正常，实际 ' + tone());
if (dot() !== undefined) throw new Error('恢复后页签红点必须消失，实际 ' + dot());
// 规划失败 → 红；成功后自动变回。
state.modules.planner = {success: false, failure: 'search_timeout', path_revision: 3};
update(state);
const planTone = () => panel('planner').querySelector('.module-state').dataset.tone;
if (planTone() !== 'danger') throw new Error('规划失败必须标红，实际 ' + planTone());
state.modules.planner = {success: true, failure: 'none', path_revision: 4};
update(state);
if (planTone() !== 'good') throw new Error('规划恢复后应变回正常，实际 ' + planTone());

// 6) **逐字段**红：出问题的必须是那一行指标，不是整块。
const rows = dl => [...dl.children].map(r => [r.children[0].textContent, r.dataset.tone || '']);
state.modules.planner = {success: false, failure: 'search_timeout', path_revision: 3,
                         consecutive_failures: 2, plan_wall_ms: 41.5};
update(state);
const planRows = rows(panel('planner').querySelector('.fields-primary'));
const red = Object.fromEntries(planRows);
if (red['规划成功'] !== 'danger') throw new Error('规划失败行必须红，实际 ' + JSON.stringify(planRows));
if (red['失败原因'] !== 'danger') throw new Error('失败原因行必须红，实际 ' + JSON.stringify(planRows));
if (red['整拍耗时'] === 'danger') throw new Error('正常指标不该染红：' + JSON.stringify(planRows));
// 展开区里同样逐字段判色（40 多个指标里哪条不对，要在那一行看出来）。
expandedModules.add('planner');
render();
const allPlanner = Object.fromEntries(rows(panel('planner').querySelector('.fields-all')));
if (allPlanner['连续失败'] !== 'danger') throw new Error('连续失败>0 必须红');
expandedModules.delete('planner');
state.modules.planner = {success: true, failure: 'none', path_revision: 4,
                         consecutive_failures: 0, plan_wall_ms: 38.0};
update(state);
const healed = Object.fromEntries(rows(panel('planner').querySelector('.fields-primary')));
if (healed['规划成功'] !== 'good') throw new Error('恢复后必须褪回，实际 ' + JSON.stringify(healed));

count = [stateLine, plannerText, tone(), planTone()].join(' :: ');
`;
context.MODULES = {};
const out = vm.runInContext(probe, context);
process.exitCode = 0;
console.log(out);
"""


def _find_engine():
    for name in ('node', 'nodejs', 'bun', 'deno'):
        path = shutil.which(name)
        if path:
            return path
    candidate = '/opt/DSH NEXT/dsh-desktop-next'
    return candidate if os.path.isfile(candidate) else None


def test_renders_primary_then_expands_to_all():
    """真跑脚本：默认页只显示主要指标，展开后显示全部（含主要），页签切换生效。"""
    engine = _find_engine()
    if not engine:
        pytest.skip('本机无 JS 引擎（node/bun/deno），只做了静态结构检查；不得据此认为已完整验证')
    with tempfile.TemporaryDirectory() as tmp:
        stub = os.path.join(tmp, 'dom_stub.js')
        runner = os.path.join(tmp, 'runner.js')
        with open(stub, 'w', encoding='utf-8') as fh:
            fh.write(DOM_STUB)
        with open(runner, 'w', encoding='utf-8') as fh:
            fh.write(RUNNER)
        env = dict(os.environ, ELECTRON_RUN_AS_NODE='1')
        proc = subprocess.run([engine, runner, SCRIPT, stub], capture_output=True,
                              text=True, timeout=120, env=env)
    assert proc.returncode == 0, '模块子页渲染失败：\nstdout=%s\nstderr=%s' % (
        proc.stdout.strip(), proc.stderr.strip()[:1500])
    # 状态行按判定文案上屏（不是原始 `SLOW`），主要指标用中文标签 + 单位。
    assert '安全干预' in proc.stdout, proc.stdout
    assert '路径版本=3' in proc.stdout, proc.stdout
    assert '整拍耗时=41.5 ms' in proc.stdout, proc.stdout
