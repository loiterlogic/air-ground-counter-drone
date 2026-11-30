<a id="top"></a>
# 地面安全层：判定、标定与验收

> **Status**：accepted（2026-11-18；来源 [ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)、[ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)、[ADR-0010](../../docs/adr/0010-safety-thresholds-and-failsafe.md#top)）
> **适用范围**：`ground_safety_filter` 的判定与验收**规则**。输入契约、地图取值语义、状态枚举与档位模型在 [ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#inputs)；方向化定档在 [ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)。**现行数值只在配置与 ADR 里**，本文不复述。

**数值纪律**：参数分两类——**有实测出处、可进默认值** 与 **结构已定但绝对值为占位**。两类**不得混读**；现行值以 `ground.yaml` / `safety_policy.hpp` 与 ADR-0045 为准，占位值**不得**据此宣称安全达标。

<a id="state"></a>
## 1. 状态机与不变量

<a id="state-set"></a>
### 1.1 状态枚举

状态机**必须**是显式枚举（不是隐式布尔），**唯一真源**是 [ADR-0045 (d)](../../docs/adr/0045-ground-safety-layer-self-owned.md#fail-states)；代码常数须与枚举逐项一致。任一非 `PASS` / `SLOW` 状态 → **零速**。

<a id="invariants"></a>
### 1.2 不变量（任一被违反即 `PARAM_INVALID` 并拒绝启动）

> **执行开关不在这张表里**：`enforce` 只控制常规算法判定是否落到输出。关闭时判据仍执行；实时输入断流的零速看门狗不受此开关影响。见 [ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#observe-mode)。

1. `0 < d_emergency < d_collision < d_safety`（档位顺序，[ADR-0010](../../docs/adr/0010-safety-thresholds-and-failsafe.md#top)）。
2. `d_recover_pass > d_safety` 且 `d_recover_slow > d_collision`（恢复门槛严格高于进入门槛）。
3. `t_*_timeout ≥ 3 ×` 对应发布周期（地图 / 车体 / 命令 / 任务状态）。
4. `v_cap`、`ω_cap` 不超过车体模型上限（与 `agc_sim/config/car.yaml` 同源）。
5. `budget_ms > 0`、`sweep_cell_limit > 0`、所有阈值有限。

<a id="order"></a>
### 1.3 判定顺序（**不可交换**）

```
① 参数闸（启动期一次；非法即拒绝启动）
② 时钟闸：未来 stamp 超出该输入允许范围 → CLOCK_ANOMALY（仅地面里程计允许小幅偏差）
③ 输入存在性闸：无命令 / 无地图 / 无车体 / 无许可 → 对应状态
④ 输入时效闸：超时 → 对应状态
⑤ 一致性闸：地图几何 / 坐标系 / odom_valid → MAP_INVALID / BODY_INVALID
⑥ 许可闸：任务状态不在许可集合 → NO_PERMIT
⑦ 可停性闸：footprint 扫掠 → 阻挡 / 未知 / 未知占比
⑧ 定档：PASS / SLOW / STOP_COLLISION / STOP_EMERGENCY（含迟滞）
⑨ 裁剪与发布（`finish()`；执行开关 `enforce=false` 时跳过裁剪，见 ADR-0045 (k)）
```

先算扫掠会把「没有地图」误报成「前方未知」（调参方向相反）；许可闸晚于一致性闸，避免用 `NO_PERMIT` 掩盖真正的失效源。

<a id="cases"></a>
### 1.4 判定用例

判定用例（空地图、全 unknown、各输入过期 / 未来时钟、静止与扫掠障碍、边缘相切、内切带、代价带、迟滞与恢复、启动零速、限幅、倒车、纯旋转、预算与参数非法等）是**可执行判据**，真源在 `src/agc_ground/test/test_safety_policy.cpp` 与 `scripts/checks/`；本文不复制用例。

<a id="directional"></a>
### 1.5 定档量：方向化走廊净空

定档用**沿当前运动方向的走廊净空**（车体宽度带内的纵向间隙），**不是**各向同性 `d_min_m`。定义与边界（`d_corridor < 0` 时三档一律不成立、侧方障碍只经扫掠生效、原地旋转退化为各向同性）见 [ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)。

<a id="edge"></a>
### 1.6 「仅边缘相交」的边界口径

扫掠区按 footprint 真实闭包（不是格中心）膨胀 `cell_epsilon` 后取格，判碰撞用**格中心是否落在膨胀闭包内**——「擦边」判碰撞。`cell_epsilon` 与格分辨率、footprint 离散误差一起标定，**不得取 0**。

<a id="consistency"></a>
### 1.7 「一致性闸」检查什么

| 检查 | 判据 | 不通过 |
|---|---|---|
| 地图坐标系 | `header.frame_id == world` | `MAP_INVALID` |
| 命令坐标系 | `header.frame_id == car/base_link` | `INVALID` |
| 地图几何 | `resolution>0`、`width/height>0`、`data.size()==width*height`、原点有限 | `MAP_INVALID` |
| 地图与车体同域 | 车体 `(x,y)` 在地图矩形内；在外按 **unknown** 处理（不是自由） | — |
| 车体有效性 | `odom_valid`、四元数有限且单位范数、协方差有限 | `BODY_INVALID` |
| 命令有效性 | 六分量有限、差速车 `|linear.y| ≤ eps` | `INVALID` |

<a id="calibration"></a>
## 2. 标定方案（真实差速车、可重放）

<a id="calib-order"></a>
### 2.1 顺序（前一步输出是后一步输入，不得乱序）

`①动力学 v_max/ω_max/a_brake` → `②反应窗口 T_react` → `③制动距离 s_brake(v)=v·T_react+v²/(2a)` → `④时间窗口（各 ≥3× 发布周期）` → `⑤距离档` → `⑥迟滞 N/d_recover_*` → `⑦离散误差 cell_epsilon` → `⑧预算` → `⑨逃逸能力 slow_min_ratio 的物理下限`。

- **⑨ 单列的理由**：`SLOW` 同比例裁 `v` 与 `ω`，横移随 `ω` 变小而变小——裁得越狠越不会躲；下限由 `slowRatioFloor()` 反解，低于下限拒绝启动。
- **动力学必须先于档位**：三档距离全部由 `s_brake` 与 `T_react` 推出。

<a id="capability"></a>
### 2.2 能力主张

横向逃逸能力、`max_offset`、折扣与 `slow_min_ratio` 的**现行值与口径**见 [ADR-0045 (j)](../../docs/adr/0045-ground-safety-layer-self-owned.md#top)；三处必须同值（`rl.yaml` / `ground.yaml` / `safety_policy.hpp`），由 `check_safety_lateral_consistency.py` 守护。**不得**声称「安全带内会减速」——能力是否足以减速是标定结论，不是默认行为。

<a id="calib-measure"></a>
### 2.3 横向逃逸的测量口径（三条，缺一即量错）

1. **横移取「垂直于初始航向的位移投影」**，不是世界 `y` 差值（仅初始 yaw≈0 时相等）。
2. **起点在命令发出之前取**：原地打角会先转不前进。
3. **SLOW 起点用「静止 `d_min_m` + 实际命令后档位」双判据**：从合规出生配置开始，静止 `d_min_m` 落在碰撞档与安全档之间，再用正式命令确认 `state==SLOW` 且 `v_out>0`。不在运行中搬动车体。

**可重放**：每轮逐拍真值轨迹落 `escape_arc_traces.json`，离线重算横向位移与折扣；最小值 / 折扣 / 失败样本必须别人能自己重算。

<a id="calib-data"></a>
### 2.4 必须记录的数据字段（缺一即判定标定无效）

| 字段 | 含义 |
|---|---|
| `run_id` / `git_commit` / `params_hash` | 可复现身份 |
| `v_cmd_raw` / `v_cmd_safe` / `ω_cmd_raw` / `ω_cmd_safe` | 原始与有效速度（同拍配对） |
| `v_truth` / `x` / `y` / `yaw` | 车体真值 |
| `sweep_cells` / `budget_used_ms` | 计算量 |
| `d_min_m` / `d_corridor_m`（及各自 `_cell`） | 各向同性净空（**不参与定档**）与方向化走廊净空（**定档用**） |
| `map_age_s` / `cmd_age_s` / `body_age_s` / `permit_age_s` | 四类输入年龄 |
| `unknown_ratio_swept` / `tier` / `reason` | 未知占比、档位与原因 |
| `gz_contact` / `stop_distance_m` | 真实接触与真值停稳位移 |

<a id="replay"></a>
**可重放**：以录制的输入序列离线重跑判定类，逐拍输出与在线一致。

**口径纪律**（缺一即对拍失真）：① `now_s` 必须与输入 stamp 同一时基；② `now_s = max(各已收到输入的 stamp)`；③ 年龄是输入、原样回喂。重放只复现**判定**，不复现 QoS / 发现 / 时钟同步 / 在线耗时。

<a id="calib-targets"></a>
### 2.5 标定要回答的问题

1. **最大安全速度**：安全档内出现阻挡时多大 `v` 仍能停住 ⇒ `v_safe(d)` 曲线，不是单一常数。
2. **横向逃逸能力**：实测可达距离与反应窗口的关系 ⇒ `SLOW` 的 `ω` 上限须与之一致。
3. **离散误差**：`cell_epsilon` 取多大才既不过度保守又不漏报（对每例真实接触比较连续几何 / 栅格判定 / GZ 真值，取栅格判定在「不乐观」前提下尽量小，不得取 0）。
4. **端到端延迟**：命令发布 → 判定 → 发布 → 中继 → 物理响应的 p50/p95；`T_react` 取 p95。
5. **未知占比阈值分布**：阈值不得落在正常行驶分布中位数附近。

**完成判据**：`#calib-data` 每字段有值（`null` 须 `not_applicable`，不得以 0 冒充）；五问各有实测数字 + 出处；离线重跑与在线逐拍 diff 为空；重标定触发器写清（换底盘 / 摩擦面 / 地图分辨率 / footprint ⇒ 全部重标）。

<a id="acceptance"></a>
## 3. 整链验收矩阵

<a id="layers"></a>
### 3.1 三层递进（先逻辑、再规模、最后 GUI 取证）

| 层 | 环境 | 能证明什么 | **不能**证明什么 |
|---|---|---|---|
| L-逻辑台架 | 无 ROS、无仿真，喂录制输入序列 | 判定用例、状态机与迟滞、诊断字段 | 真实动力学安全、时序、可见性 |
| L-规模 | headless 整链 | 长时间不崩、预算与帧率达标、无第二命令者、失源即停 | GUI 可见性与人工判读 |
| L-GUI | GUI 整链（关键场景） | 限速 / 停车可**看见**、恢复不误放行 | 规模统计 |

顺序不可颠倒：L-逻辑通过后才进 L-规模；L-规模结果**不得**当动力学安全证据。

<a id="matrix"></a>
### 3.2 矩阵（每格给出判据与证据字段）

| # | 场景 | 判据（数值取预登记阈值） | 证据字段 |
|---|---|---|---|
| 1 | 正常放行 | `tier==PASS` 占比达预登记阈值，`v_cmd_safe==v_cmd_raw`（除限幅） | `tier` 序列 |
| 2 | 障碍前限速 | 先 `SLOW` 且 `v_cmd_safe < v_cmd_raw` | `tier` / 速度对 |
| 3 | 障碍前停车 | `STOP_COLLISION`；停稳位移在碰撞档上界内 | `stop_distance_m` |
| 4 | 急停 | `STOP_EMERGENCY` 且 `gz_contact==0` | `gz_contact` |
| 5 | 地图失源（SIGSTOP `map_adapter`） | 超时后 `MAP_STALE`，真值在盲行 + 制动上界内停住 | `map_age_s` / 位移 |
| 6 | 命令失源（命令源停发） | `NO_COMMAND`，零速 | `cmd_age_s` |
| 7 | 车体失源（SIGSTOP `ground_odom_adapter`） | `BODY_INVALID`，零速 | `body_age_s` |
| 8 | 许可撤销（任务 abort） | `NO_PERMIT`，零速 | `tier` |
| 9 | 地图无效（强制 `valid=false`） | `MAP_INVALID`，零速 | `valid` 序列 |
| 10 | 启动无命令 | **每一拍都有**零速输出，无空窗 | 发布计数 vs 周期 |
| 11 | 恢复不误放行 | `STOP*` 至少持续 `N` 拍，之后才 `PASS` | `tier` + 拍数 |
| 12 | 唯一执行口 | 地面命令发布者数 `==1`，中继发布者唯一 | `ros2 topic info -v` |
| 13 | 预算 | `budget_used_ms` p99 ≤ `budget_ms`，无误触发 | 预算直方图 |
| 14 | 接触真值关系 | 版本化记录本层 `tier` ↔ GZ 接触真值 | 对拍表 |

**证据登记**：每格产物必须含 `params_hash` + `git_commit`；**用例 4 / 3 必须成对**（只有「停住了」而无「本来会撞」的对照不构成安全证据）；失源类各自独立取证，用例 10 必须按拍统计。

<a id="version"></a>
### 3.3 指标口径版本化

保留旧字段与旧历史值，新增 `definition_version` 标注新口径，并写明与旧口径**不可逐值对照**。

<a id="prereq"></a>
## 4. 地图可消费性

- 规划层 `nav_msgs/OccupancyGrid` `/agc/map`；逐格元数据 `/agc/map/cell_meta` 只供离线标定 / GUI，**不进实时判定**。
- unknown（`-1`）与代价带（`1–98`）都**不是已知自由**，`>=100` 才是阻挡；订阅集合**不含** `scan` / 点云 / costmap（输入契约见 ADR-0045 (a)）。
- 能力缺口以 [ADR-0045](../../docs/adr/0045-ground-safety-layer-self-owned.md#top) 的 Consequences 为准，**不得**据此宣称达标。

## 5. 自动核对

- `python3 -m pytest -q`：`test_safety_policy.cpp` 与安全层离线单测；`scripts/checks/check_safety_lateral_consistency.py` 校验 `max_offset` 三处同值。
- `scripts/run/run_smoke.py` 的 `docs` / `offline` 组：判据与文档一致。