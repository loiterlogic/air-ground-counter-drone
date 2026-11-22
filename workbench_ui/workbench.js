'use strict';

const $ = id => document.getElementById(id);
const windowMode = $('config').elements.namedItem('mode');
const phaseSteps = document.querySelectorAll('[data-phase]');
const STAGES = {
  idle: '等待启动', preflight: '检查运行环境', world: '启动仿真世界',
  readiness: '等待模块就绪', task: '任务初始化', running: '运行中',
  finishing: '正在收尾与归档', stopping: '正在停止', completed: '运行结束',
  stopped: '运行已停止', failed: '运行异常结束',
};
const CHECKS = {
  start_service: '任务服务', gt_car_fresh: '地面实体', gt_target_fresh: '目标实体',
  cmd_vel_fresh: '地面控制回路', odom_valid: '地面里程计', air_odom_fresh: '空中里程计',
};
const GROUPS = {main: '主使用', validation: '功能验证'};
const MAP_LABELS = {
  yard: '工业场站', empty_field: '空地', sparse_map: '疏障碍对照', dense_map: '密障碍压力图',
};
const SAFETY = {
  PASS: '放行', SLOW: '安全干预 · 限速', STOP_EMERGENCY: '安全干预 · 紧急停车',
  STOP_COLLISION: '安全干预 · 停车', NO_PERMIT: '等待运行许可', STARTUP: '正在初始化',
  NO_COMMAND: '等待控制输入', MAP_MISSING: '等待地图', MAP_STALE: '地图数据超龄',
  MAP_INVALID: '地图无效', BODY_INVALID: '车体状态无效', CLOCK_ANOMALY: '时钟异常',
  PARAM_INVALID: '参数无效', BUDGET_EXCEEDED: '安全层计算超时',
};
const RECOVERY = {
  DISABLED: '恢复未启用', TRACKING: '跟随阶段', MONITORING: '监测中',
  FAILED_STOP: '恢复失败 · 停车',
};

let options;
let state = {stage: 'idle'};
let busy = false;
let syncedConfig = false;
let revision = 0;

function setText(node, text) {
  if (node.textContent !== text) node.textContent = text;
}

function showText(node, value) {
  setText(node, value || '');
  node.hidden = !value;
}

function entries(node, pairs) {
  node.replaceChildren(...pairs.map(([key, value]) => {
    const row = document.createElement('div');
    const name = document.createElement('dt');
    const detail = document.createElement('dd');
    name.textContent = key;
    detail.textContent = value;
    row.append(name, detail);
    return row;
  }));
}

async function api(path, payload) {
  const request = payload === undefined ? {} : {
    method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(payload),
  };
  const response = await fetch(path, request);
  const data = await response.json();
  if (!response.ok) throw new Error(data.error || `请求失败（${response.status}）`);
  return data;
}

function previewConfig() {
  const entities = $('entities').value;
  $('planner').disabled = entities !== 'all';
  $('trajectory-tracker').disabled = entities !== 'all';
  showText($('entities-note'), entities === 'target' ? '观察目标运动，使用「停止本次运行」结束。'
    : entities === 'air' ? '观察空中感知，使用「停止本次运行」结束。' : '');
  setText($('rviz-note'), entities === 'target' ? '仅目标模式请开启 Gazebo GUI 观察运动。'
    : 'Gazebo GUI 开关独立于 RViz。');
  $('mode-note').hidden = windowMode.value !== 'headless';
}

function fillSelect(id, entries) {
  $(id).replaceChildren(...entries.map(([value, label]) => new Option(label, value)));
}

function fillGrouped(id, entries) {
  $(id).replaceChildren(...Object.entries(GROUPS).flatMap(([kind, label]) => {
    if (!entries[kind]?.length) return [];
    const group = document.createElement('optgroup');
    group.label = label;
    for (const [value, text] of entries[kind]) group.append(new Option(text, value));
    return [group];
  }));
}

function applyPreset() {
  const preset = options.scenes[$('scene').value];
  $('map').value = preset.map;
  $('target-motion').value = preset.target_motion;
}

function moduleState(name, data, active, entities) {
  if (entities === 'target' || (entities === 'air' && name !== 'map')) {
    return ['本次未启用', '', 'neutral'];
  }
  if (!data) return [active ? '等待诊断' : '暂无运行数据', '', 'neutral'];
  const historical = active ? '' : '运行期间最后记录';
  if (active && name !== 'planner' && data.age_s > 5) {
    return ['诊断未更新', `距上次收到 ${data.age_s.toFixed(1)} s`, 'warn'];
  }
  if (name === 'map') return [data.valid ? '地图有效' : '地图无效', historical, data.valid ? 'good' : 'warn'];
  if (name === 'planner') {
    const details = [];
    if (data.path_revision > 0) details.push(`最近发布版本 ${data.path_revision}`);
    if (data.plan_wall_ms != null) details.push(`${data.plan_wall_ms.toFixed(1)} ms`);
    if (data.failure && data.failure !== 'none') details.push(data.failure);
    const label = data.success === false ? '最近一次规划失败'
      : data.path_revision > 0 ? '已发布路径' : '等待路径发布';
    return [label, details.join(' · '), data.success === false ? 'warn' : 'good'];
  }
  if (name === 'tracking') {
    const label = data.state === 'FAILED_STOP' ? RECOVERY.FAILED_STOP
      : data.inputs_trusted === false ? '跟踪输入未就绪'
        : (RECOVERY[data.state] || data.state || '已收到恢复诊断');
    const detail = [data.action, data.classification].filter(Boolean).join(' · ');
    return [label, detail || historical, data.state === 'FAILED_STOP' || data.inputs_trusted === false ? 'warn' : 'neutral'];
  }
  return [SAFETY[data.state] || data.state || '已收到安全诊断', data.reason || historical,
    data.state === 'PASS' ? 'good' : 'warn'];
}

function render() {
  if (!options) return;
  const {active, stage, task, terminal, terminal_reason: terminalReason, config} = state;
  const entities = config?.entities || 'all';
  $('inputs').disabled = Boolean(active || busy);
  $('stop').hidden = !active;
  $('stop').disabled = busy || stage === 'stopping' || stage === 'finishing';
  const failed = stage === 'failed' || (stage === 'completed' && state.exit_code !== 0);
  $('stage').dataset.tone = failed ? 'warn' : stage === 'running' ? 'good' : 'neutral';
  setText($('stage'), STAGES[stage] || STAGES.idle);
  const taskStale = active && state.task_age_s > 5;
  showText($('task-state'), terminal || (taskStale ? '任务状态未更新' : task?.label));
  const waiting = stage === 'readiness' && state.pending?.length
    ? `等待 ${state.pending.map(key => CHECKS[key] || key).join('、')}` : '';
  const reason = state.error || waiting || (terminal ? terminalReason : (!taskStale && task?.reason ? task.reason_text : ''));
  showText($('task-reason'), reason);

  let phase = 'preparing';
  if (stage === 'idle') phase = '';
  if (stage === 'running') phase = 'executing';
  if (['finishing', 'stopping', 'completed', 'stopped'].includes(stage) || state.report_ready) phase = 'archiving';
  for (const step of phaseSteps) {
    if (step.dataset.phase === phase) step.setAttribute('aria-current', 'step');
    else step.removeAttribute('aria-current');
  }

  $('run-meta').hidden = !config;
  if (config) {
    const meta = [['地图', MAP_LABELS[config.map] || config.map],
      ['目标运动', options.target_motions[config.target_motion]],
      ['实体组合', options.entities[entities]],
      ['Gazebo GUI', config.mode === 'gui' ? '开启' : '关闭']];
    if (config.scene !== options.default_scene) meta.unshift(['预设', options.scenes[config.scene]?.label || config.scene]);
    if (state.run_id) meta.push(['运行 ID', state.run_id]);
    entries($('run-meta'), meta);
  }
  for (const module of document.querySelectorAll('[data-module]')) {
    const name = module.dataset.module;
    const [label, detail, tone] = moduleState(name, state.modules?.[name], active, entities);
    const line = module.querySelector('.module-state');
    setText(line, label);
    line.dataset.tone = tone;
    showText(module.querySelector('.detail'), detail);
  }
  $('report').hidden = !state.report_ready;
  $('generate').hidden = Boolean(state.report_exists);
  $('generate').disabled = busy;
  $('download').hidden = !state.report_exists;
  $('metrics').hidden = !state.report_exists;
  if (state.report_ready) {
    setText($('report-state'), state.report_exists ? '报告已生成' : state.summary_available
      ? '数据已归档，可生成本次报告。' : '运行记录已归档，报告会标记缺测指标。');
  }
  if (state.report_exists) {
    $('download').href = `/report?run_id=${encodeURIComponent(state.run_id)}`;
    entries($('metrics'), state.metrics.map(([name, value, unit]) => [name,
      value === null ? '未采集' : `${Number.isInteger(value) ? value : Number(value.toFixed(4))} ${unit}`.trim()]));
  }
}

function update(data) {
  state = data;
  if (!syncedConfig && data.config) {
    $('scene').value = data.config.scene;
    $('map').value = data.config.map;
    $('target-motion').value = data.config.target_motion;
    $('entities').value = data.config.entities;
    $('planner').value = data.config.planner;
    $('trajectory-tracker').value = data.config.trajectory_tracker;
    windowMode.value = data.config.mode;
    previewConfig();
  }
  syncedConfig = true;
  render();
}

async function change(path, payload) {
  busy = true;
  revision += 1;
  showText($('notice'), '');
  render();
  try {
    update(await api(path, payload));
  } catch (error) {
    showText($('notice'), error.message);
  } finally {
    busy = false;
    render();
  }
}

async function poll() {
  const seen = revision;
  if (!busy) {
    try {
      const data = await api('/api/status');
      if (seen === revision) update(data);
      if ($('notice').dataset.connection) {
        delete $('notice').dataset.connection;
        showText($('notice'), '');
      }
    } catch {
      $('notice').dataset.connection = 'lost';
      showText($('notice'), '工作台连接中断，正在重试。');
    }
  }
  setTimeout(poll, 850);
}

async function init() {
  try {
    options = await api('/api/options');
    fillGrouped('scene', Object.fromEntries(Object.keys(GROUPS).map(kind => [kind,
      Object.entries(options.scenes).filter(([, preset]) => preset.kind === kind)
        .map(([id, preset]) => [id, preset.label])])));
    fillGrouped('map', Object.fromEntries(Object.entries(options.maps).map(([kind, ids]) => [kind,
      ids.map(id => [id, MAP_LABELS[id] || id])])));
    fillSelect('target-motion', Object.entries(options.target_motions));
    fillSelect('entities', Object.entries(options.entities));
    fillSelect('planner', Object.entries(options.planners));
    fillSelect('trajectory-tracker', Object.entries(options.trajectory_trackers));
    $('scene').value = options.default_scene;
    $('entities').value = options.default_entities;
    applyPreset();
    $('defaults').textContent = `后端 ${options.backend} · seed ${options.seed}`;
    for (const module of document.querySelectorAll('[data-module]')) {
      module.querySelector('.algorithm').textContent = options.algorithms[module.dataset.module];
    }
    previewConfig();
    poll();
  } catch (error) {
    showText($('notice'), `读取运行配置失败。${error.message}`);
  }
}

$('config').addEventListener('change', event => {
  if (event.target.id === 'scene') applyPreset();
  previewConfig();
});
$('config').addEventListener('submit', event => {
  event.preventDefault();
  if (busy || state.active) return;
  change('/api/run', {
    scene: $('scene').value, map: $('map').value, target_motion: $('target-motion').value,
    entities: $('entities').value, planner: $('planner').value,
    trajectory_tracker: $('trajectory-tracker').value, gui: windowMode.value === 'gui',
  });
});
$('stop').addEventListener('click', () => change('/api/stop', {}));
$('generate').addEventListener('click', () => change('/api/report', {run_id: state.run_id}));
init();
