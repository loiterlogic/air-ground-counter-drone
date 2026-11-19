<a id="goal"></a>
## 目标

把工作区里 2026-11-19 这批未提交的地面链改造（含三篇新 ADR 及其实现、判据脚本）**验收入库**，并让 `CURRENT.md` 与代码一致。这条链是其余四条链的共同前置：状态表落后于代码本身就是 [ADR-0002](../adr/0002-docs-source-of-truth-and-reference-discipline.md#top) 的断链风险。

<a id="scope"></a>
## 实施边界

- **不**改算法、不调参数、不新增功能。本任务只做验收、证据归位与提交。
- **不**动第 1–4 条链的任何内容（它们各自立项，见同目录后续文件）。
- 验收不通过时**不提交**，按失败证据登记并转返工；不把"跑不通"记成"已验收"。

<a id="state"></a>
## 现场基线

未提交：38 个已改文件 + 9 个新文件，含：

| 新 ADR | 状态 | 附带实现 / 判据 |
|---|---|---|
| [ADR-0056](../adr/0056-ground-path-tracking-feedforward-feedback.md#top) 路径跟踪前馈-反馈 | accepted（2026-11-19） | `agc_rl/agc_rl/pursuit.py`、`test_pursuit.py`、`scripts/checks/check_pursuit_closed_loop.py` |
| [ADR-0057](../adr/0057-ground-replan-budget-and-lifetime.md#top) 重规划预算与寿命 | accepted（2026-11-19） | `agc_ground` 规划器、`ground.yaml` |
| [ADR-0058](../adr/0058-perception-map-self-filter.md#top) 感知地图本车排除 | accepted（2026-11-19） | `map_adapter.cpp` 的 `clearSelfFootprint`、`test_self_filter.cpp` |

另：`docs/adr/README.md`、`0013`、`0035`、`0053` 与 `实验产物规范`、`scripts/README.md`、根 `README.md` 均有配套改动（索引、计数、契约行）。

<a id="steps"></a>
## 步骤

1. **回归入口**（全部现有闸门，不新造）：
   - `python3 scripts/run/run_smoke.py` —— 9 组（entry / geometry / config / messages / docs / index / offline / dds / toolchain），组预算 300 s。
   - `python3 scripts/checks/check_pursuit_closed_loop.py` —— [ADR-0056](../adr/0056-ground-path-tracking-feedforward-feedback.md#top) 指定的闭环判据（直线 / 圆弧 / 大横向偏差三工况）。
   - `python3 scripts/checks/check_doc_counts.py` —— `scripts/README.md` 与 ADR 索引已把 static 计数改为 13，本项是对账项。
   - `python3 scripts/checks/check_experiments_layout.py --static`、`python3 scripts/tools/adr_index.py --check`。
   - 包级单测：`src/agc_rl/test/test_pursuit.py`、`src/agc_perception/test/test_self_filter.cpp`、`src/agc_ground/test/test_planner_algorithms.cpp`、`src/agc_task/test/test_run_logger_mission_fco.py`（按包构建口径跑，需 `colcon build` 后 `colcon test`）。
2. **证据归位**：[ADR-0058](../adr/0058-perception-map-self-filter.md#top) 的整链表（`start_collision` 2146→0、有效运动 13.1 m→49.5 m、5%→16% 拍）与 [ADR-0056](../adr/0056-ground-path-tracking-feedforward-feedback.md#top) 的收敛实测（2.0 m→0.000 m / 58 拍）在 `experiments/` 索引里**没有对应 campaign**（现索引 9 个，全 `closed` + `demo`）。按[收录标准](../conventions/实验产物规范.md#accept)五条判：留 campaign 登记，或"把数字移入 ADR 后不留目录"——**须用户裁定**，不得由执行方自选。
3. **提交**：一批提交，commit message 按主题分段（ADR / 实现 / 判据 / 文档计数）。
4. **改写 `.coordination/CURRENT.md`**（Leader 独占）：状态、任务 ID、轮次、最近结档。

<a id="exit"></a>
## 出口判据

- 冒烟 9/9 绿，且 `docs` 组含放宽后的 `check_plan_dir.py`（在办任务文件存在时仍 PASS）。
- `check_pursuit_closed_loop.py` 退出码 0；三个包的单测全过。
- 证据归位二选一已执行完毕：要么 `experiments/` 有登记且 `check_experiments_layout.py` 绿，要么数字只在 ADR 且无悬空 campaign 引用。
- 工作区干净（`git status` 无未提交的地面链改动），HEAD 含三篇 ADR。
- `CURRENT.md` 不再是"空闲 + 停在 11-17"。

<a id="deps"></a>
## 依赖与并行

- **前置**：无。本链是其余四条链的公共前置。
- **独占**：构建（`colcon build`）与任何仿真运行；同一时刻不得有其它链占用。
- **不做**：不在此链里跑 `yard` / `sparse_map` / `dense_map` 整链实测（那属整链实测链）。

<a id="discipline"></a>
## 纪律

- 失败如实登记：`TIMEOUT` 就是失败（[硬约束 hc-4](../adr/0020-package-boundaries-and-runtime-topology.md#hc-4)）。
- 结论归位后才删本文件；删除不得产生断链。
