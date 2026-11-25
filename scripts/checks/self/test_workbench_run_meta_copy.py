"""运行 ID 复制按钮的**重复追加**回归：真跑 `workbench.js`，不只看括号配平。

**为什么需要**：`entries()` 在内容未变时**不重建**节点（为了保住"已复制"文案与焦点），
而复制按钮是在 `entries()` 之后**追加**到那一行的。只要追加写成无条件的
`row.lastElementChild.append(copyButton(...))`，每轮 850 ms 轮询就多一个按钮——
页面上会出现几十个"复制"，而 `test_workbench_assets.py` 的结构闸全程为绿
（语法没错，错在"每次 render 都执行一次"）。

本检查用最小 DOM 桩把脚本真跑起来：加载 → 喂同一份状态 → 连续 render 两次，
断言运行 ID 行里**恰好一个** `.copy-id`。有 JS 引擎才跑；没有则显式跳过。

运行：
  python3 -m pytest scripts/checks/self/test_workbench_run_meta_copy.py -q
"""

import os
import shutil
import subprocess
import tempfile

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))))
SCRIPT = os.path.join(ROOT, 'workbench_ui', 'workbench.js')

# 最小 DOM：够 workbench.js 的顶层语句与 render() 走完，不模拟样式与事件语义。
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
  querySelectorAll(selector) { return []; }
}
function matches(node, selector) {
  if (selector.startsWith('.')) return node.className.split(/\s+/).includes(selector.slice(1));
  if (selector.startsWith('#')) return node.id === selector.slice(1);
  return node.tagName === selector.toUpperCase();
}
class OptionNode extends Node {
  constructor(text, value) { super('option'); this.textContent = text; this.value = value; }
}
const nodes = new Map();
const document = {
  getElementById(id) {
    if (!nodes.has(id)) { const el = new Node('div'); el.id = id; nodes.set(id, el); }
    return nodes.get(id);
  },
  createElement(tag) { return new Node(tag); },
  // 顶层语句会查询页签容器与模块面板：桩给一个空节点，够 addEventListener 挂上即可。
  querySelector(selector) { return new Node('div'); },
  querySelectorAll() { return []; },
  body: new Node('body'),
};
const navigator = {clipboard: {writeText: async () => {}}};
const window = {mode: {value: 'headless'}};
// init() 的 /api/options 失败即可：本检查只驱动 render()。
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

const status = {
  active: true, stage: 'running', task: {label: '地面车前往目标'}, terminal: null,
  terminal_reason: '', config: {
    scene: 'custom', map: 'sparse_map', target_motion: 'static', entities: 'all',
    planner: 'hybrid_astar', trajectory_tracker: 'onboard', safety_mode: 'observe', mode: 'headless',
  },
  run_id: '20261123-custom-0-170923-0245',
  metrics: [], modules: {}, task_age_s: 0, pending: [], error: '', exit_code: 0,
};
// 桩里的 const 是 vm 的词法绑定，不进 context 对象——所以断言也放进同一 context 执行。
const probe = `
options = {target_motions: {}, entities: {}, maps: {}, scenes: {}, planners: {},
  trajectory_trackers: {}, safety_modes: {}, default_scene: 'custom', algorithms: {}};
update(status);
update(status);   // 第二次：内容未变，entries() 不重建，追加必须幂等。
const row = [...document.getElementById('run-meta').children]
  .find(item => item.firstElementChild && item.firstElementChild.textContent === '运行 ID');
if (!row) { throw new Error('运行 ID 行不存在'); }
row.lastElementChild.children.filter(node => node.className === 'copy-id').length;
`;
const count = vm.runInContext(probe, Object.assign(context, {status}));
console.log('copy-buttons=' + count);
process.exit(count === 1 ? 0 : 1);
"""


def _find_js_engine():
    for name in ('node', 'nodejs', 'bun', 'deno'):
        path = shutil.which(name)
        if path:
            return path
    for candidate in ('/opt/DSH NEXT/dsh-desktop-next',):
        if os.path.isfile(candidate):
            return candidate
    return None


def test_render_does_not_duplicate_run_id_copy_button():
    """同一份状态连喂两次：运行 ID 行只能有一个复制按钮（轮询每 850 ms 一次）。"""
    engine = _find_js_engine()
    if not engine:
        pytest.skip('本机无 JS 引擎（node/bun/deno），无法执行脚本；'
                    '本检查不得据此认为已通过')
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
    assert proc.returncode == 0, (
        '运行 ID 行的复制按钮数量不对（每次轮询都会追加一个，页面上会出现成片"复制"）：\n'
        'stdout=%s\nstderr=%s' % (proc.stdout.strip(), proc.stderr.strip()[:1200]))
    assert 'copy-buttons=1' in proc.stdout, proc.stdout
