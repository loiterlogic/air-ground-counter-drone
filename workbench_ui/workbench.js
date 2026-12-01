'use strict';

const $ = id => document.getElementById(id);
const windowMode = $('config').elements.namedItem('mode');
const rvizMode = $('config').elements.namedItem('rviz');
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
// 安全层执行方式（ADR-0045 (k)）：判定与执行是两件事——观察臂照常报风险，但不改命令。
const SAFETY_MODE_NOTE = {
  enforce: '超过安全距离档位时减速或停车，命令由安全层改写。',
  observe: '照常上报碰撞风险与档位，但命令原样透传。用于评估算法本身，产物不可作为安全结论。',
};
const SAFETY_ENFORCE_LABEL = {true: '正常干预', false: '只判定不执行'};
const RECOVERY = {
  DISABLED: '恢复未启用', TRACKING: '跟随阶段', MONITORING: '监测中',
  FAILED_STOP: '恢复失败 · 停车',
};
// 每页默认显示的**主要指标**：只放"看这一眼就知道这模块在干什么"的字段。
// 后端已把诊断 JSON 的全部字段写进 status.json，这里只决定先给人看哪几个。
const MODULE_PRIMARY = {
  map: ['valid', 'update_seq', 'version_hash'],
  planner: ['success', 'failure', 'path_revision', 'plan_wall_ms', 'path_length_m'],
  tracking: ['state', 'action', 'classification', 'inputs_trusted'],
  safety: ['state', 'reason', 'enforce', 'enforced'],
};
const FIELD_LABELS = {
  age_s: '数据年龄', valid: '地图有效', update_seq: '更新序号', version_hash: '版本指纹',
  algorithm: '运行算法', tracker_algorithm: '跟踪算法', tracker_fault: '跟踪器异常',
  policy_algorithm: '局部策略',
  success: '规划成功', failure: '失败原因', outcome: '结果', planning_time_ms: '搜索耗时',
  plan_wall_ms: '整拍耗时', expanded_nodes: '展开节点', raw_path_points: '原始点数',
  final_path_points: '最终点数', path_length_m: '路径长度', clearance_min_m: '最小净空',
  max_curvature: '最大曲率', max_linear_accel: '最大加速度', max_linear_decel: '最大减速度',
  max_angular_accel: '最大角加速度', max_angular_velocity: '最大角速度',
  optimization_ran: '执行优化', optimization_time_ms: '优化耗时',
  optimization_iterations: '优化迭代', optimization_stopped_reason: '优化停止原因',
  detail: '细节', replan_reason: '重规划原因', start_speed_mps: '起始速度',
  consecutive_failures: '连续失败', failed_attempts: '累计失败', replan_requests: '重规划请求',
  last_replan_request: '最近重规划请求', path_revision: '路径版本', anchor_mode: '锚点模式',
  anchor_reject: '锚点拒绝', anchor_ahead_m: '锚点提前量', anchor_bridge_m: '桥接长度',
  anchor_seam_jump_rad: '接缝跳变', anchor_lateral_m: '横向偏差',
  start_snapshot_wait_ms: '起始快照等待', retryable_failure: '可重试失败',
  map_growth_free_delta: '地图增长', planning_map_stamp_ns: '规划地图时戳',
  planning_self_map_stamp_ns: '自车快照时戳', planning_self_observation_stamp_ns: '自车观测时戳',
  planning_self_used: '使用自车快照', anchor_suspended: '锚点挂起', map_signature: '地图签名',
  enabled: '恢复启用', state: '状态', classification: '归类', action: '动作',
  align_w: '对准角速度', replan_request: '重算请求', attempts: '尝试次数',
  max_attempts: '尝试上限', stalled_s: '停滞时长', progress_m: '位移进展',
  progress_rad: '转角进展', event_elapsed_s: '事件已历', budget_left_s: '剩余预算',
  latched: '已锁存', safety_stop: '安全停车', reason: '原因', events_total: '事件总数',
  events_recovered: '已恢复', events_failed: '恢复失败', path_id: '路径标识',
  safety_state: '安全层档位', cmd_v: '命令线速度', cmd_w: '命令角速度',
  heading_err: '航向误差', authorized: '任务授权', inputs_trusted: '输入可信',
  at_goal: '到达目标', path_end: '到达路径末端', odom_speed_mps: '实测速度', sim_s: '仿真时刻',
  driving: '允许驱动', enforce: '执行开关', enforced: '本拍已执行',
  v_raw: '命令速度', w_raw: '命令角速度', v_out: '输出速度', w_out: '输出角速度',
  map_age_s: '地图年龄', cmd_age_s: '命令年龄', body_age_s: '车体年龄', permit_age_s: '许可年龄',
  s_brake_m: '制动距离', d_min_m: '最小净空', d_min_cell: '最小净空格',
  d_corridor_m: '方向净空', d_corridor_cell: '方向净空格',
  swept_cells: '扫掠格数', swept_blocked: '扫掠阻挡', swept_unknown: '扫掠未知',
  unknown_ratio: '未知占比', budget_ms: '单拍预算', params: '阈值',
};
const FIELD_UNITS = {
  planning_time_ms: 'ms', plan_wall_ms: 'ms', optimization_time_ms: 'ms',
  start_snapshot_wait_ms: 'ms', budget_ms: 'ms', path_length_m: 'm',
  clearance_min_m: 'm', anchor_ahead_m: 'm', anchor_bridge_m: 'm', anchor_lateral_m: 'm',
  start_speed_mps: 'm/s', odom_speed_mps: 'm/s', cmd_v: 'm/s', cmd_w: 'rad/s',
  v_raw: 'm/s', w_raw: 'rad/s', v_out: 'm/s', w_out: 'rad/s', align_w: 'rad/s',
  heading_err: 'rad', stalled_s: 's', age_s: 's', map_age_s: 's', cmd_age_s: 's',
  body_age_s: 's', permit_age_s: 's', s_brake_m: 'm', d_min_m: 'm', d_corridor_m: 'm',
  anchor_seam_jump_rad: 'rad', unknown_ratio: '', budget_left_s: 's', sim_s: 's',
  progress_m: 'm', progress_rad: 'rad', event_elapsed_s: 's',
  max_curvature: '1/m', max_linear_accel: 'm/s²', max_linear_decel: 'm/s²',
  max_angular_accel: 'rad/s²', max_angular_velocity: 'rad/s',
};

let options;
let state = {stage: 'idle'};
let dashboard = null;
let activeDashView = 'preflight';
let dashPollCounter = 0;
let busy = false;
let syncedConfig = false;
let revision = 0;
let activeModule = 'map';
const expandedModules = new Set();

function setText(node, text) {
  if (node.textContent !== text) node.textContent = text;
}

function showText(node, value) {
  setText(node, value || '');
  node.hidden = !value;
}

// 复制运行 ID：终端里最常要做的事（查产物、跑 compare、贴 issue）。
// `navigator.clipboard` 在本页可用（127.0.0.1 属安全上下文），但仍保留 execCommand 退路：
// 有人用 localhost / 自定义映射访问时，安全上下文判定未必一致。
async function copyText(text) {
  try {
    await navigator.clipboard.writeText(text);
    return true;
  } catch {
    try {
      const area = document.createElement('textarea');
      area.value = text;
      area.setAttribute('readonly', '');
      area.style.position = 'fixed';
      area.style.opacity = '0';
      document.body.append(area);
      area.select();
      const ok = document.execCommand('copy');
      area.remove();
      return ok;
    } catch {
      return false;
    }
  }
}

function copyButton(text) {
  const button = document.createElement('button');
  button.type = 'button';
  button.className = 'copy-id';
  button.dataset.copy = text;
  button.setAttribute('aria-label', `复制运行 ID ${text}`);
  button.title = '复制运行 ID';
  button.textContent = '复制';
  return button;
}

function entries(node, pairs) {
  // 轮询每 850 ms 调一次 render。内容没变就**不重建**：重建会重置子节点状态
  // （复制按钮的"已复制"文案、键盘焦点），让按钮在点击后瞬间失焦。
  const signature = JSON.stringify(pairs);
  if (node.dataset.signature === signature) return;
  node.dataset.signature = signature;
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
  $('safety-mode').disabled = entities !== 'all';
  setText($('safety-mode-note'), entities === 'all'
    ? SAFETY_MODE_NOTE[$('safety-mode').value] || '' : '仅三实体整链运行时适用。');
  showText($('entities-note'), entities === 'target' ? '观察目标运动，使用「停止本次运行」结束。'
    : entities === 'air' ? '观察空中感知，使用「停止本次运行」结束。' : '');
  showText($('mode-note'), entities === 'target' ? '仅目标模式建议开启 Gazebo GUI 观察运动。'
    : windowMode.value === 'headless'
      ? 'Headless 模式不启动 Gazebo 渲染客户端；规模统计受等价验证约束。' : '');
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
  // 诊断停了也是"有问题"：模块本该持续发，停发就是链路断了（与 `cmd_vel_fresh` 同口径）。
  if (active && name !== 'planner' && data.age_s > 5) {
    return ['诊断未更新', `距上次收到 ${data.age_s.toFixed(1)} s`, 'danger'];
  }
  // 严重度只有三档：`neutral`（没在跑 / 未启用）、`good`（正常）、`danger`（有问题）。
  // 红是**状态量**：这一拍有问题就红，恢复后自然变回，不靠任何"确认"动作清除。
  if (name === 'map') {
    return [data.valid ? '地图有效' : '地图无效', historical, data.valid ? 'good' : 'danger'];
  }
  if (name === 'planner') {
    const details = [];
    if (data.path_revision > 0) details.push(`最近发布版本 ${data.path_revision}`);
    if (data.plan_wall_ms != null) details.push(`${data.plan_wall_ms.toFixed(1)} ms`);
    if (data.failure && data.failure !== 'none') details.push(data.failure);
    const label = data.success === false ? '最近一次规划失败'
      : data.path_revision > 0 ? '已发布路径' : '等待路径发布';
    return [label, details.join(' · '), data.success === false ? 'danger' : 'good'];
  }
  if (name === 'tracking') {
    const label = data.state === 'FAILED_STOP' ? RECOVERY.FAILED_STOP
      : data.inputs_trusted === false ? '跟踪输入未就绪'
        : (RECOVERY[data.state] || data.state || '已收到恢复诊断');
    const detail = [data.action, data.classification].filter(Boolean).join(' · ');
    const broken = data.state === 'FAILED_STOP' || data.inputs_trusted === false;
    return [label, detail || historical, broken ? 'danger' : 'neutral'];
  }
  // 观察臂：`state` 仍是真实判定（"若启用会怎样"），`enforced===false` 才说明没真动手。
  // 面板若只显示 state，会把"判定会停车"读成"已经停车"，这是本页最容易骗人的一格。
  const judged = SAFETY[data.state] || data.state || '已收到安全诊断';
  const observing = data.enforced === false;
  const label = observing ? `观察 · ${SAFETY_ENFORCE_LABEL[false]}` : judged;
  const detail = [observing ? `判定：${judged}` : '',
    observing ? '命令未改写' : (data.reason || '')].filter(Boolean).join(' · ');
  // 判定的**档位**决定颜色：PASS 绿；SLOW / 各类 STOP 与失效态红；观察臂同样按判定着色
  // （它确实在报风险），只在文案里说明命令没被改写。
  const tone = data.state === 'PASS' ? 'good'
    : observing && (data.state === 'STARTUP' || data.state === 'NO_COMMAND') ? 'neutral'
      : 'danger';
  return [label, detail || historical, tone];
}

function fieldLabel(key) {
  return FIELD_LABELS[key] || key;
}

function fieldValue(key, value) {
  const unit = FIELD_UNITS[key] || '';
  let text;
  if (value === null || value === undefined) text = '—';
  else if (typeof value === 'boolean') text = value ? '是' : '否';
  else if (typeof value === 'number') {
    // 计数类保持整数原样，物理量保留 3 位有效小数；避免 1.2000000000000002 这种噪声。
    text = Number.isInteger(value) ? String(value)
      : Math.abs(value) >= 100 ? value.toFixed(0) : String(Number(value.toFixed(3)));
  } else text = String(value);
  return unit && text !== '—' ? `${text} ${unit}`.trim() : text;
}

// 单个指标"有问题"的判据：**逐字段**判定，不靠模块整体状态反推。
// 这就是「40 多个指标里到底哪一条不对」的答案——红的必须是那一行，不是标题。
const PROBLEM = {
  // 规划
  success: v => v === false,
  failure: v => v != null && v !== '' && v !== 'none',
  consecutive_failures: v => Number(v) > 0,
  retryable_failure: v => v === true,
  // 地图
  valid: v => v === false,
  // 跟踪 / 恢复
  inputs_trusted: v => v === false,
  tracker_fault: v => Boolean(v),
  stalled_s: v => Number(v) > 0,
  latched: v => v === true,
  at_goal: () => false,
  classification: v => v === 'input_invalid' || v === 'failed',
  // 安全层：这几个在 JSON 里是 0/1 整数，不是 true/false。
  swept_blocked: v => Number(v) > 0,
  swept_unknown: v => Number(v) > 0,
  unknown_ratio: v => Number(v) > 0,
  map_age_s: v => Number(v) > 0,
};
const DANGER_STATES = {
  safety: v => v !== 'PASS' && v !== 'STARTUP',
  tracking: v => v === 'FAILED_STOP',
  map: () => false,
  planner: () => false,
};
const isNum = v => typeof v === 'number' && Number.isFinite(v);

// 距离类阈值：净空掉到碰撞档以下才算"有问题"（安全档以内只是临近）。
function clearanceProblem(data) {
  const r = data.params && typeof data.params === 'string'
    ? /d_collision=([\d.]+)/.exec(data.params) : null;
  const limit = r ? Number(r[1]) : 2.0;
  return key => (key === 'd_min_m' || key === 'd_corridor_m')
    && isNum(data[key]) && data[key] >= 0 && data[key] < limit;
}

function fieldProblem(module, key, data) {
  const value = data[key];
  // 状态行单独判：`DANGER_STATES` 按**模块名**索引，不能拿字段名去查（那是永远查不到的键）。
  if (key === 'state' && DANGER_STATES[module] && DANGER_STATES[module](value)) return true;
  // `enforce` 关着是评估臂的**显式选择**，不是故障；开了却没执行才是。
  if (key === 'enforced') return data.enforce === true && value === false;
  if (PROBLEM[key]) return PROBLEM[key](value);
  return false;
}

function renderFields(node, data, keys, module) {
  if (!node) return;
  const clearance = data ? clearanceProblem(data) : () => false;
  const pairs = keys.filter(key => data && key in data)
    .map(key => [fieldLabel(key), fieldValue(key, data[key]),
      fieldProblem(module, key, data) || clearance(key) ? 'danger' : 'good']);
  // 与 entries() 同因：轮询每 850 ms 一次，内容没变就不重建（否则展开态下整表闪烁）。
  const signature = JSON.stringify(pairs);
  if (node.dataset.signature === signature) return;
  node.dataset.signature = signature;
  node.replaceChildren(...pairs.map(([key, value, tone]) => {
    const row = document.createElement('div');
    const name = document.createElement('dt');
    const detail = document.createElement('dd');
    name.textContent = key;
    detail.textContent = value;
    // 只有出问题的那一行红；正常行标 `good`（视觉上仍是中性），不整片染红。
    row.dataset.tone = tone;
    row.append(name, detail);
    return row;
  }));
}

// 展开区是**全部**指标：主要那几个排在最前，其余按后端给的顺序。
function allKeysOf(name, data) {
  if (!data) return [];
  const primary = (MODULE_PRIMARY[name] || []).filter(key => key in data);
  const rest = Object.keys(data).filter(key => !primary.includes(key));
  return [...primary, ...rest];
}

function renderModule(module, data) {
  const name = module.dataset.module;
  const keys = MODULE_PRIMARY[name] || [];
  const primary = module.querySelector('.fields-primary');
  const all = module.querySelector('.fields-all');
  const expander = module.querySelector('.expander');
  renderFields(primary, data, keys, name);
  const allKeys = allKeysOf(name, data);
  renderFields(all, data, allKeys, name);
  // 没有数据（未启用 / 该模块还没发诊断）时整块不占位，只留状态行说明原因。
  primary.hidden = !data || !keys.some(key => key in data);
  const expanded = expandedModules.has(name);
  expander.hidden = allKeys.length === 0;
  expander.setAttribute('aria-expanded', expanded ? 'true' : 'false');
  expander.textContent = expanded ? `收起全部指标（${allKeys.length}）`
    : `展开全部指标（${allKeys.length}）`;
  all.hidden = !expanded || allKeys.length === 0;
}

function selectModule(name, focus) {
  const tab = document.querySelector(`[data-module-tab="${name}"]`);
  if (!tab) return;
  activeModule = name;
  for (const other of document.querySelectorAll('[data-module-tab]')) {
    const selected = other.dataset.moduleTab === name;
    other.setAttribute('aria-selected', selected ? 'true' : 'false');
    other.tabIndex = selected ? 0 : -1;
  }
  for (const panel of document.querySelectorAll('.module-panel')) {
    panel.hidden = panel.dataset.module !== name;
  }
  if (focus) tab.focus();
}

function render() {
  if (!options) return;
  const {active, stage, task, terminal, terminal_reason: terminalReason, config} = state;
  const entities = config?.entities || 'all';
  $('inputs').disabled = Boolean(active || busy);
  $('stop').hidden = !active;
  $('stop').disabled = busy || stage === 'stopping' || stage === 'finishing';
  const failed = stage === 'failed' || (stage === 'completed' && state.exit_code !== 0);
  // 运行异常结束也按"有问题"标红；恢复正常后（重新开始）自然回到中性。
  $('stage').dataset.tone = failed ? 'danger' : stage === 'running' ? 'good' : 'neutral';
  setText($('stage'), STAGES[stage] || STAGES.idle);
  const taskStale = active && state.task_age_s > 5;
  showText($('task-state'), terminal || (taskStale ? '任务状态未更新' : task?.label));
  const waiting = stage === 'readiness' && state.pending?.length
    ? `等待 ${state.pending.map(key => CHECKS[key] || key).join('、')}` : '';
  const reason = state.error || waiting || (terminal ? terminalReason : (!taskStale && task?.reason ? task.reason_text : ''));
  showText($('task-reason'), reason);

  // 实时速度：主数值是 `/agc/ground/odom` 的**实测**速度，括号里给命令值做对照。
  // 两者长期背离说明命令没被执行（打滑 / 限幅 / 停发），是排查启停问题的第一手证据。
  const speed = state.speed;
  const speedRow = $('speed');
  speedRow.hidden = !config || entities === 'target';
  if (!speedRow.hidden) {
    const measured = speed?.speed_mps;
    const cmd = speed?.cmd_v_mps;
    setText($('speed-now'), measured != null ? `${measured.toFixed(2)} m/s` : '—');
    setText($('speed-peak'), speed?.peak_mps != null ? `${speed.peak_mps.toFixed(2)} m/s` : '—');
    setText($('speed-cmd'), cmd != null ? `${cmd.toFixed(2)} m/s` : '—');
  }

  let phase = 'preparing';
  if (stage === 'idle') phase = '';
  if (stage === 'running') phase = 'executing';
  if (['finishing', 'stopping', 'completed', 'stopped'].includes(stage)) phase = 'archiving';
  for (const step of phaseSteps) {
    if (step.dataset.phase === phase) step.setAttribute('aria-current', 'step');
    else step.removeAttribute('aria-current');
  }

  $('run-meta').hidden = !config;
  if (config) {
    const meta = [['地图', MAP_LABELS[config.map] || config.map],
      ['目标运动', options.target_motions[config.target_motion]],
      ['实体组合', options.entities[entities]],
      ...(config.safety_mode ? [['安全层执行', options.safety_modes[config.safety_mode]
        || config.safety_mode]] : []),
      ['Gazebo GUI', config.mode === 'gui' ? '开启' : '关闭'],
      ['RViz', config.rviz === false ? '关闭' : '开启']];
    if (config.scene !== options.default_scene) meta.unshift(['预设', options.scenes[config.scene]?.label || config.scene]);
    if (state.run_id) meta.push(['运行 ID', state.run_id]);
    entries($('run-meta'), meta);
    // 运行 ID 那一行追加复制的快捷入口（只在该次运行已有 ID 时出现）。
    if (state.run_id) {
      const row = [...$('run-meta').children].find(
        item => item.firstElementChild?.textContent === '运行 ID');
      // entries() 在内容不变时不重建节点，这里必须自己幂等，否则每次轮询都追加一个按钮。
      if (row && !row.lastElementChild.querySelector('.copy-id')) {
        row.lastElementChild.append(copyButton(state.run_id));
      }
    }
  }
  for (const module of document.querySelectorAll('[data-module]')) {
    const name = module.dataset.module;
    const data = state.modules?.[name];
    const algoNode = module.querySelector('.algorithm');
    if (algoNode) {
      const selected = name === 'planner' && config?.planner
        ? (options.planners?.[config.planner] || config.planner)
        : name === 'tracking' && config?.trajectory_tracker
          ? (options.trajectory_trackers?.[config.trajectory_tracker] || config.trajectory_tracker)
          : options.algorithms?.[name];
      if (selected) setText(algoNode, selected);
    }
    const [label, detail, tone] = moduleState(name, data, active, entities);
    const line = module.querySelector('.module-state');
    setText(line, label);
    line.dataset.tone = tone;
    // 页签上的红点同步：不切页也能看出哪一页现在有问题。
    const tab = document.querySelector(`[data-module-tab="${name}"]`);
    if (tab) {
      if (tone === 'danger') tab.dataset.severity = 'problem';
      else delete tab.dataset.severity;
    }
    showText(module.querySelector('.detail'), detail);
    renderModule(module, (entities === 'target' || (entities === 'air' && name !== 'map'))
      ? null : data);
  }
  renderDashboard();
}

const DDS_CATEGORY_LABELS = {
  camera: '相机', footprint: '足迹', lidar: '激光', grid: '栅格', control: '控制', other: '其他',
};

function selectDashView(view) {
  activeDashView = view;
  for (const btn of document.querySelectorAll('[data-dash-view]')) {
    btn.setAttribute('aria-pressed', btn.dataset.dashView === view ? 'true' : 'false');
  }
  for (const panel of document.querySelectorAll('[data-dash-panel]')) {
    panel.hidden = panel.dataset.dashPanel !== view;
  }
}

function setKpiTone(id, isDanger) {
  const el = $(id);
  if (!el) return;
  if (isDanger) el.dataset.tone = 'danger';
  else delete el.dataset.tone;
}

function setDashProblemDot(view, hasProblem) {
  const btn = document.querySelector(`[data-dash-view="${view}"]`);
  if (!btn) return;
  if (hasProblem) btn.dataset.severity = 'problem';
  else delete btn.dataset.severity;
}

function renderDashboard() {
  if (!$('perf-dashboard')) return;
  const perf = state.perf || dashboard?.perf || null;
  const preflight = dashboard?.preflight || null;
  const checks = preflight?.checks || [];
  const active = Boolean(state.active);

  const rtf = perf?.clock?.rtf;
  const rtfProblem = active && isNum(rtf) && rtf < 0.5;
  setText($('dash-rtf'), isNum(rtf) ? `${rtf.toFixed(2)}x` : '—');
  setKpiTone('kpi-rtf', rtfProblem);

  const renderCheck = checks.find(c => c.key === 'render_accel');
  const liveRenderer = perf?.renderer?.renderer;
  const preflightRenderer = renderCheck?.data?.primary_renderer;
  const rendererName = liveRenderer || preflightRenderer || (state.config?.mode === 'headless' ? 'headless' : '—');
  const rendererProblem = Boolean(perf?.renderer?.is_software)
    || renderCheck?.status === 'FAIL';
  setText($('dash-renderer'), rendererName.length > 26 ? `${rendererName.slice(0, 25)}…` : rendererName);
  setKpiTone('kpi-renderer', rendererProblem);

  const procTotals = perf?.processes?.totals;
  const cpuText = procTotals && procTotals.count > 0
    ? `${procTotals.cpu_pct.toFixed(0)}% · ${procTotals.rss_mb.toFixed(0)} MB`
    : '空闲';
  setText($('dash-cpu-rss'), cpuText);
  setKpiTone('kpi-cpu', false);

  const dds = perf?.dds;
  const ddsTotal = dds?.total_mb_s;
  setText($('dash-dds-bw'), isNum(ddsTotal) && ddsTotal > 0 ? `${ddsTotal.toFixed(2)} MB/s` : '—');
  setKpiTone('kpi-dds', false);

  const preflightFail = preflight ? !preflight.ok : false;
  const okCount = preflight?.counts?.OK || 0;
  const failCount = preflight?.counts?.FAIL || 0;
  const preflightText = !preflight ? '读取中…'
    : preflightFail ? `未通过（${failCount} 项失败）` : `通过（${okCount}/${checks.length}）`;
  setText($('dash-preflight-summary'), preflightText);
  setKpiTone('kpi-preflight', preflightFail);
  setDashProblemDot('preflight', preflightFail || rendererProblem);
  setDashProblemDot('processes', rtfProblem);

  // 1) 环境与渲染自检列表
  const checkList = $('dash-checks');
  const checkSig = JSON.stringify(checks.map(c => [c.key, c.status, c.detail]));
  if (checkList && checkList.dataset.signature !== checkSig) {
    checkList.dataset.signature = checkSig;
    checkList.replaceChildren(...checks.map(c => {
      const li = document.createElement('li');
      if (c.status === 'FAIL') li.dataset.tone = 'danger';
      const st = document.createElement('span');
      st.className = 'chk-status';
      st.textContent = c.status;
      const name = document.createElement('span');
      name.className = 'chk-name';
      name.textContent = c.name;
      const detail = document.createElement('span');
      detail.className = 'chk-detail';
      detail.textContent = c.detail;
      li.append(st, name, detail);
      if (c.status === 'FAIL' && c.hints?.length) {
        const hint = document.createElement('span');
        hint.className = 'chk-hints';
        hint.textContent = c.hints.join('；');
        li.append(hint);
      }
      return li;
    }));
  }

  // 2) 进程热点表
  const procRows = perf?.processes?.processes || [];
  const activeRows = procRows.filter(r => r.count > 0);
  const procNote = $('dash-proc-note');
  setText(procNote, activeRows.length
    ? `采样 ${procTotals.count} 个 AGC 进程（合计 CPU ${procTotals.cpu_pct.toFixed(1)}% · RSS ${procTotals.rss_mb.toFixed(1)} MB）`
    : '当前无仿真进程运行，启动仿真后自动显示各节点 CPU% 与 RSS 内存。');
  const procBody = $('dash-proc-body');
  const sortedRows = [...(activeRows.length ? activeRows : procRows)]
    .sort((a, b) => (b.cpu_pct - a.cpu_pct) || (b.rss_mb - a.rss_mb));
  const procSig = JSON.stringify(sortedRows.map(r => [r.key, r.count, r.cpu_pct, r.rss_mb]));
  if (procBody && procBody.dataset.signature !== procSig) {
    procBody.dataset.signature = procSig;
    const scale = Math.max(100, ...sortedRows.map(r => r.cpu_pct || 0));
    procBody.replaceChildren(...sortedRows.map(r => {
      const tr = document.createElement('tr');
      const tdName = document.createElement('td');
      tdName.textContent = r.label;
      const tdCount = document.createElement('td');
      tdCount.className = 'num';
      tdCount.textContent = String(r.count);
      const tdCpu = document.createElement('td');
      tdCpu.className = 'num';
      const wrap = document.createElement('span');
      wrap.className = 'cpu-bar-cell';
      const bar = document.createElement('span');
      bar.className = 'cpu-bar';
      const fill = document.createElement('span');
      fill.className = 'cpu-bar-fill';
      fill.style.width = `${Math.min(100, Math.round((r.cpu_pct / scale) * 100))}%`;
      bar.append(fill);
      const val = document.createElement('span');
      val.textContent = r.count > 0 ? `${r.cpu_pct.toFixed(1)}%` : '—';
      wrap.append(bar, val);
      tdCpu.append(wrap);
      const tdRss = document.createElement('td');
      tdRss.className = 'num';
      tdRss.textContent = r.count > 0 ? r.rss_mb.toFixed(1) : '—';
      tr.append(tdName, tdCount, tdCpu, tdRss);
      return tr;
    }));
  }

  // 3) DDS 话题带宽表
  const ddsTopics = dds?.topics || [];
  const ddsNote = $('dash-dds-note');
  if (dds && ddsTopics.some(t => t.msg_count > 0)) {
    const cats = Object.entries(dds.by_category_mb_s || {})
      .filter(([, v]) => v > 0)
      .map(([k, v]) => `${DDS_CATEGORY_LABELS[k] || k} ${v.toFixed(2)} MB/s`)
      .join(' · ');
    setText(ddsNote, `滑动窗口 ${dds.window_s} s · 合计 ${dds.total_mb_s.toFixed(3)} MB/s${cats ? `（${cats}）` : ''}`);
  } else {
    setText(ddsNote, '仿真运行并开始发布深度图 / LiDAR / 栅格后显示实时 DDS 带宽（raw 零反序列化采样）。');
  }
  const ddsBody = $('dash-dds-body');
  const sortedTopics = [...ddsTopics].sort((a, b) => (b.mb_s - a.mb_s) || (b.msg_count - a.msg_count));
  const ddsSig = JSON.stringify(sortedTopics.map(t => [t.topic, t.mb_s, t.hz, t.avg_kb]));
  if (ddsBody && ddsBody.dataset.signature !== ddsSig) {
    ddsBody.dataset.signature = ddsSig;
    ddsBody.replaceChildren(...sortedTopics.map(t => {
      const tr = document.createElement('tr');
      const tdTopic = document.createElement('td');
      tdTopic.textContent = t.label;
      tdTopic.title = t.topic;
      const tdCat = document.createElement('td');
      tdCat.textContent = DDS_CATEGORY_LABELS[t.category] || t.category;
      const tdMb = document.createElement('td');
      tdMb.className = 'num';
      tdMb.textContent = t.msg_count > 0 ? t.mb_s.toFixed(3) : '—';
      const tdHz = document.createElement('td');
      tdHz.className = 'num';
      tdHz.textContent = t.msg_count > 0 ? t.hz.toFixed(1) : '—';
      const tdKb = document.createElement('td');
      tdKb.className = 'num';
      tdKb.textContent = t.msg_count > 0 ? t.avg_kb.toFixed(1) : '—';
      tr.append(tdTopic, tdCat, tdMb, tdHz, tdKb);
      return tr;
    }));
  }

  // 4) 历史性能基线表
  const baselines = dashboard?.baselines || [];
  const flatEntries = baselines.flatMap(b => (b.entries || []).map(e => ({batch: b.id, ...e})));
  const baseTable = $('dash-baseline-table');
  const baseNote = $('dash-baseline-note');
  if (baseTable && baseNote) {
    baseTable.hidden = flatEntries.length === 0;
    setText(baseNote, flatEntries.length
      ? `已加载 ${baselines.length} 批性能基线（experiments/perf-baseline/）。`
      : '暂无性能基线记录。运行 python3 scripts/tools/perf_baseline.py --scenarios dense_map,s08 --modes headless,gui 采集后自动展示。');
    const baseBody = $('dash-baseline-body');
    const baseSig = JSON.stringify(flatEntries);
    if (baseBody && baseBody.dataset.signature !== baseSig) {
      baseBody.dataset.signature = baseSig;
      baseBody.replaceChildren(...flatEntries.map(e => {
        const tr = document.createElement('tr');
        if (e.status && e.status !== 'ok' && e.status !== 'dry_run') tr.dataset.tone = 'danger';
        const cells = [
          e.batch,
          e.scenario || '—',
          e.mode || '—',
          e.ablation || '—',
          isNum(e.rtf_mean) ? `${e.rtf_mean.toFixed(2)}x` : (e.status || '—'),
          isNum(e.total_cpu_pct) ? `${e.total_cpu_pct.toFixed(1)}%` : '—',
          isNum(e.total_rss_mb) ? e.total_rss_mb.toFixed(0) : '—',
          isNum(e.dds_total_mb_s) ? e.dds_total_mb_s.toFixed(2) : '—',
        ];
        cells.forEach((txt, idx) => {
          const td = document.createElement('td');
          if (idx >= 4) td.className = 'num';
          td.textContent = txt;
          tr.append(td);
        });
        return tr;
      }));
    }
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
    if (data.config.safety_mode) $('safety-mode').value = data.config.safety_mode;
    windowMode.value = data.config.mode;
    rvizMode.value = data.config.rviz === false ? 'off' : 'on';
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

async function refreshDashboard(force) {
  try {
    dashboard = force ? await api('/api/dashboard/refresh', {}) : await api('/api/dashboard');
    renderDashboard();
  } catch {
    // 仪表盘为辅助观测，单次读取失败不覆盖主状态通知。
  }
}

async function poll() {
  const seen = revision;
  if (!busy) {
    try {
      const data = await api('/api/status');
      if (seen === revision) update(data);
      dashPollCounter += 1;
      if (!dashboard || dashPollCounter % 2 === 0) {
        await refreshDashboard(false);
      }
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
    fillSelect('safety-mode', Object.entries(options.safety_modes));
    $('safety-mode').value = options.default_safety_mode;
    rvizMode.value = options.default_rviz || 'on';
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
    trajectory_tracker: $('trajectory-tracker').value,
    safety_mode: $('safety-mode').value, gui: windowMode.value === 'gui',
    rviz: rvizMode.value === 'on',
  });
});
$('run-meta').addEventListener('click', async event => {
  const button = event.target.closest('.copy-id');
  if (!button) return;
  const ok = await copyText(button.dataset.copy || '');
  const label = ok ? '已复制' : '复制失败';
  setText(button, label);
  // 屏幕阅读器看不到按钮文案的瞬时变化，用 role=status 播报一次。
  const note = $('copy-note');
  setText(note, ok ? `已复制运行 ID ${button.dataset.copy}` : '复制失败，请手动选中运行 ID');
  setTimeout(() => {
    setText(button, '复制');
    setText(note, '');
  }, 1600);
});
$('stop').addEventListener('click', () => change('/api/stop', {}));
// 模块子页：页签切换按 WAI-ARIA tabs 口径（左右/Home/End 移动焦点并切换，点击直接切）。
document.querySelector('.module-tabs').addEventListener('click', event => {
  const tab = event.target.closest('[data-module-tab]');
  if (tab) selectModule(tab.dataset.moduleTab, false);
});
document.querySelector('.module-tabs').addEventListener('keydown', event => {
  const tabs = [...document.querySelectorAll('[data-module-tab]')];
  const index = tabs.findIndex(tab => tab.dataset.moduleTab === activeModule);
  if (index < 0) return;
  const next = {ArrowRight: index + 1, ArrowLeft: index - 1, Home: 0, End: tabs.length - 1}[event.key];
  if (next === undefined) return;
  event.preventDefault();
  const target = tabs[(next + tabs.length) % tabs.length];
  selectModule(target.dataset.moduleTab, true);
});
document.querySelector('.module-section').addEventListener('click', event => {
  const button = event.target.closest('.expander');
  if (!button) return;
  const name = button.closest('[data-module]').dataset.module;
  if (expandedModules.has(name)) expandedModules.delete(name);
  else expandedModules.add(name);
  render();
});
document.querySelector('.dash-views')?.addEventListener('click', event => {
  const button = event.target.closest('[data-dash-view]');
  if (button) selectDashView(button.dataset.dashView);
});
$('dash-refresh')?.addEventListener('click', async () => {
  const btn = $('dash-refresh');
  btn.disabled = true;
  try {
    await refreshDashboard(true);
  } finally {
    btn.disabled = false;
  }
});

selectDashView(activeDashView);
selectModule(activeModule, false);
init();
