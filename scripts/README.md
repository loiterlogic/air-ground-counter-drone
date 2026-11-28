# scripts/ 索引

> 仓库级可执行脚本与核查**全部**在这棵树里：根 `tests/` 已取消，历史 `research/` / `archive/` 已删除
> （一次性脚本用完即删，历史查 `git log`）。规则见 [ADR-0052](../docs/adr/0052-script-single-tree-and-base-lib.md#top)。
> **本索引由 [`checks/self/test_scripts_index.py`](checks/self/test_scripts_index.py) 自动核对**：目录实况、本表、角色白名单任一处漂移即测试失败。

```bash
./run_demo.sh test                                  # 唯一冒烟入口（= scripts/run/run_smoke.py）
python3 scripts/run/run_smoke.py --list             # 看它要跑什么
python3 scripts/checks/docs/docs_link_check.py      # 文档链接/锚点
python3 scripts/tools/adr_index.py --check          # ADR 索引漂移
python3 -m pytest -q                                # 离线单测（testpaths 见 pyproject.toml）
```

<a id="roles"></a>
## 目录角色

五个角色目录，职责互斥；新增顶层目录需要 ADR（ADR-0052(b)）。

| 目录 | 放什么 | 谁跑 | 出口语义 |
|---|---|---|---|
| [`lib/`](lib/) | 共享基础库：可 import、无 CLI 副作用、**≤5 个模块** | 被其他脚本 import | 无退出码（库） |
| [`checks/`](checks/) | PASS/FAIL 判据：断言行为或索引，**≤22 个** | 人按需 / 冒烟组 | 退出码 0/1/2 |
| [`run/`](run/) | 入口：冒烟、整链回归、回归矩阵、批量列举 | 人 / 定时 | 汇总退出码 |
| [`tools/`](tools/) | 长期人工工具：跑批、归档、审计、地图作者 | 人手动 | 工具语义 |
| [`demo/`](demo/) | 一键演示的运行编排（`run_demo.sh` 的实现） | `run_demo.sh` | 演示语义 |
| [`tracking/`](tracking/) | 跟踪误差取证（只读订阅、只落盘） | 人手动 | 证据 |
| `temp/` | 一次性脚本，**不入库**、用完删除（ADR-0052(f)） | 人手动 | — |

依赖方向**单向**：任何目录都可 import `lib/`；`checks/`、`run/`、`tools/` 之间**不得**互相 import，
共享逻辑一律下沉到 `lib/`（ADR-0052(c)）。

<a id="tree"></a>
## 文件表

### `lib/` — 基础库（≤5）

| 文件 | 用途 |
|---|---|
| [`checklib.py`](lib/checklib.py) | 读文件/JSON、`code_only`、`strip_code`、`dump()` 落盘与退出码、`check_categories()` 分类口径、`latest_report()`。**唯一**共享实现 |
| [`grid_geometry.py`](lib/grid_geometry.py) | 栅格几何度量（可通行率、连通域），地图类判据共用 |
| [`map_stability_recompute.py`](lib/map_stability_recompute.py) | 地图随机撒点的稳定性重算（判据本身可被测试守护） |
| [`perception_quality.py`](lib/perception_quality.py) | 感知质量集合级诊断（分位数/质量分布） |
| [`planning_metrics.py`](lib/planning_metrics.py) | 固定路点规划的矩阵、复核与度量 |

### `run/` — 入口

| 文件 | 用途 | 何时跑 |
|---|---|---|
| [`run_smoke.py`](run/run_smoke.py) | **唯一**冒烟入口：10 组离线核查与单测，只读、不启仿真；`run_demo.sh test` 委托给它 | 每次提交 |
| [`run_all.py`](run/run_all.py) | 列出/逐个跑 `checks/` 下的判据（退出码语义） | 按需 |
| [`run_evidence_checks.py`](run/run_evidence_checks.py) | 证据核查可选组的执行体（`--with-evidence`） | 有真实证据根时 |
| [`run_full_regression.py`](run/run_full_regression.py) | 整链回归：3 场景，**启仿真**，按 `report.json` 判定 | 定时 |
| [`run_regression_matrix.py`](run/run_regression_matrix.py) | 回归矩阵：四类要求逐格跑 | 里程碑 |

### `tools/` — 长期人工工具

| 文件 | 用途 | ADR |
|---|---|---|
| [`adr_index.py`](tools/adr_index.py) | 从 `docs/adr/*.md` 生成索引；`--check` 校验漂移（纯静态） | ADR-0050 |
| [`dep_audit.py`](tools/dep_audit.py) | 包依赖审计 | ADR-0020 |
| [`episode_runner.py`](tools/episode_runner.py) | 批量跑 episode、三层验收判定、run 身份关联、完整性硬门（唯一执行口） | 实验产物规范 |
| [`evidence_archive.py`](tools/evidence_archive.py) | 证据不可变归档 + intake manifest；`--list` 可枚举 | 实验产物规范 |
| [`gen_dense_map.py`](tools/gen_dense_map.py) | 高密度地图 `dense_map` 作者工具，默认拒绝覆盖 | ADR-0037 |
| [`gui_renderer_evidence.py`](tools/gui_renderer_evidence.py) | GUI 渲染后端证据（snapshot + probe），**无 `__main__`** | ADR-0021 |
| [`lock_px4_failsafe_params.sh`](tools/lock_px4_failsafe_params.sh) | 注入 PX4 失效安全参数锁定 | ADR-0015 |
| [`p1_confirmation.py`](tools/p1_confirmation.py) | 逐次核对 P1 确证账本，结批以配对区间判定三态 | [ADR-0022](../docs/adr/0022-research-propositions-and-decision-rule.md#air-tracking-dv) |
| [`p1_mode_equivalence.py`](tools/p1_mode_equivalence.py) | 逐回合核对冻结序列和停跑条件，结批后计算 P1 模式等价及逐臂率 | [ADR-0021](../docs/adr/0021-gui-headless-equivalence.md#p1-mode-equivalence) |
| [`p1_sigma_pilot.py`](tools/p1_sigma_pilot.py) | 逐回合核对 P1 headless σ 预实验冻结序列，结批报告配对 σ、χ² 区间与候选 N | [ADR-0022](../docs/adr/0022-research-propositions-and-decision-rule.md#top) |
| [`planner_replay_grid.py`](tools/planner_replay_grid.py) | 生产地图几何 → `planner_replay` 输入栅格（按 ADR-0035 分档；离线回放取证） | ADR-0048、ADR-0035 |
| [`planning_metrics_report.py`](tools/planning_metrics_report.py) | 汇总固定路点规划评测 JSON | [ADR-0060](../docs/adr/0060-static-navigation-performance-metrics.md#planning) |
| [`reclaim_evidence.py`](tools/reclaim_evidence.py) | `experiments/` + `log/` 保留策略执行器（**dry-run 默认**，`--apply` 才删） | 实验产物规范 |
| [`target_driver.py`](tools/target_driver.py) | 目标驱动（直线 / 圆周）运行时驱动 | ADR-0031 |
| [`third_party_asset_check.py`](tools/third_party_asset_check.py) | 第三方资产 provenance / 许可 / 哈希核对 | ADR-0005 |
| [`toolchain_pin_check.py`](tools/toolchain_pin_check.py) | 工具链 pin 清单核对（只读、退出码语义） | ADR-0005 |
| [`toolchain_root_check.py`](tools/toolchain_root_check.py) | 工具链根注入 / preflight 校验 | ADR-0005 |
| [`maps/gen_sparse_map.py`](tools/maps/gen_sparse_map.py) | 可通行正例地图 `sparse_map` 作者工具，一次性生成几何 yaml | ADR-0037 |

### `tracking/` — 跟踪取证

| 文件 | 用途 |
|---|---|
| [`track_err_probe.py`](tracking/track_err_probe.py) | 按仿真时间戳配对 `/agc/air/tracking_ref` 与 `/agc/air/odom`，落 `err_eff` / `err_base` 的 p50/p95；**不得**表述为契约口径 |
| [`alpha_beta_mc.py`](tracking/alpha_beta_mc.py) | α-β 跟踪器数值行为蒙特卡洛探针（只读、离线） |

### `checks/` — 判据（≤22）

| 文件 | 断言 | ADR |
|---|---|---|
| [`check_action_direction_escape.py`](checks/check_action_direction_escape.py) | 动作方向逃逸链路（节点级，需活图） | ADR-0045 |
| [`check_adr_self_containment.py`](checks/check_adr_self_containment.py) | ADR 自足：Status 单行、必备小节、无合并史与临时物引用 | ADR-0050 |
| [`check_build_type_consistency.py`](checks/check_build_type_consistency.py) | 核对已构建 CMake 包的构建类型 | 冒烟 `buildtype` 组 |
| [`check_config_orphans.py`](checks/check_config_orphans.py) | `src/*/config` 下每个 YAML 都被引用 | ADR-0037 |
| [`check_dds_contract.py`](checks/check_dds_contract.py) | DDS 契约：9 消息 ABI 字段序、发现范围不得写死 LOCALHOST | ADR-0020 |
| [`check_dense_map_layout.py`](checks/check_dense_map_layout.py) | 高密度地图几何/出生净空/激光可见 | ADR-0037 |
| [`check_doc_counts.py`](checks/check_doc_counts.py) | 文档里的 6 类计数与本文件、ADR、分类实况一致 | ADR-0002 |
| [`check_docs_current_state.py`](checks/check_docs_current_state.py) | ADR / conventions 只写当前态；superseded 篇压缩为一句指针 | ADR-0002 |
| [`check_conventions_normative.py`](checks/check_conventions_normative.py) | conventions 有来源 ADR；无过程叙事 / 决策裁定 | ADR-0002、ADR-0050 |
| [`check_pursuit_closed_loop.py`](checks/check_pursuit_closed_loop.py) | 路径跟踪律闭环收敛：直线 / 圆弧 / 大横向偏差三工况 | ADR-0056 |
| [`check_plan_dir.py`](checks/check_plan_dir.py) | `docs/plan/` 只留 README 与在办 `*.md`（无子目录 / 其它文件）；`docs/archive`、`docs/reviews`、根 `tests/` 不复活 | ADR-0002 |
| [`check_entry_syntax.py`](checks/check_entry_syntax.py) | 入口文件可解析（shell `bash -n` + Python 编译） | ADR-0052 |
| [`check_experiments_layout.py`](checks/check_experiments_layout.py) | campaign 命名、README（问题/结论带数字/保留理由/ADR）、索引一致；`--static` 跳过本地 run | 实验产物规范 |
| [`check_scene_geometry.py`](checks/check_scene_geometry.py) | 地图配置 → 世界 SDF 几何派生链一致 | ADR-0007 |
| [`check_lifecycle_bond_stop.py`](checks/check_lifecycle_bond_stop.py) | 生命周期 bond 失联停机与再配置（L4，需 ROS 图、不需仿真） | [ADR-0038](../docs/adr/0038-startup-readiness-gates.md#top) |
| [`check_contact_channel_live.py`](checks/check_contact_channel_live.py) | 接触真值通道正控：teleport 车进 `yard` 的 `hut_s`，须收到含障碍名的 `Contacts`（`/agc/ground/contact`）；不启 GUI | [ADR-0010](../docs/adr/0010-safety-thresholds-and-failsafe.md#top) |
| [`check_safety_calibration.py`](checks/check_safety_calibration.py) | 地面安全层三档标定台架（分阶段，需仿真） | ADR-0045 |
| [`check_safety_layer_live.py`](checks/check_safety_layer_live.py) | 安全层节点级三档 + `STOP_EMERGENCY` | ADR-0045 |
| [`check_safety_tiers_escape.py`](checks/check_safety_tiers_escape.py) | 三档整链逃逸判据 | ADR-0045 |
| [`check_sparse_map_layout.py`](checks/check_sparse_map_layout.py) | 可通行正例地图 7 项机械判据 | ADR-0037 |
| [`docs/docs_link_check.py`](checks/docs/docs_link_check.py) | 活跃 markdown 本地链接与锚点可解析；代码注释无裸 ADR 路径 | ADR-0002 |
| [`docs/docs_tooling_check.py`](checks/docs/docs_tooling_check.py) | 上面两个文档工具自身的口径（断链/锚点/索引幂等/漂移检测） | ADR-0002 |
| [`self/test_*.py`](checks/self/) | 脚本自身的离线单测（不启仿真、不读 ROS 产物），含本索引的自动核对 | ADR-0052 |

<a id="categories"></a>
## 三分类：哪些能进默认冒烟，哪些不能

判据按**运行前提**分三类，口径由 `checklib.check_categories()` **单一实现**（`check_doc_counts.py` 判据 e 拿它与本表逐项对账，所以"表里写 8、实际 7"会让冒烟变红）。

| 类 | 数量 | 判据 | 能否进**默认**冒烟 | 跑法 |
|---|---|---|---|---|
| `static` | **16** | 不 import `rclpy`，且不涉及 `experiments/` | **能** | `./run_demo.sh test` |
| `evidence` | **0** | 不 import `rclpy`，但接受 `--experiments-root` | 不能 | `run_evidence_checks.py` |
| `needs_sim` | **4** | `import rclpy`：判定要活着的 ROS 图 / 仿真 | 不能 | `run_all.py --run <name>` |

`docs/` 下的两个文档护栏不按此分类：`docs_link_check.py` 进冒烟 `docs` 组，`docs_tooling_check.py` 进离线单测。

### 新 clone 能跑多少（**如实登记**）

| 前提 | 数量 | 占比 | 说明 |
|---|---|---|---|
| **什么都不用准备** | **16** | **80.0%** | `static` 类；`git clone` 后直接跑 |
| 需 `experiments/` 历史证据 | **0** | **0.0%** | 现有判据不再依赖历史证据根 |
| 需活着的仿真 / ROS 图 | **4** | **20.0%** | 要 `run_demo.sh` 先起链路 |

**真正的回归防线在哪**：`run_smoke.py` 的 10 组（纯静态 + 离线单测，`git clone` 后可全绿）
+ `src/*/test/` 的 gtest（57 条，`colcon test` 可跑）+ `checks/self/` 的离线单测。
`needs_sim` 的 4 个判据的价值是**证据可复核**，不是"每次提交都跑"。

<a id="new-script"></a>
## 新增脚本前先问四句

1. 它是**被多个脚本复用**的纯逻辑吗？→ `lib/`，并加进本表；不要在脚本里复制一份。
2. 它在**断言、有退出码语义**吗？→ `checks/check_<能力>.py`，并加进本表与冒烟组。
3. 它是**入口**（把若干判据/单测编排起来）吗？→ `run/run_<对象>.py`。
4. 它是**人工跑的工具**（跑批、归档、出图、审计）吗？→ `tools/<对象>.py`，`--help` 必须可用。

四者都不是 → 它是一次性的，写 `temp/tmp_<对象>.py`，**用完删除**；同一能力第二次被需要时提升为上面四类之一（提升不需要新 ADR）。

**索引漂移靠测试拦，不靠纪律**：新增/移动/删除脚本后跑

```bash
python3 -m pytest scripts/checks/self/test_scripts_index.py -q
```

<a id="naming"></a>
## 命名

`snake_case`；`checks/check_<subject>.py`、`run/run_<subject>.py`、`tools/<subject>.py`、`temp/tmp_<subject>.py`。
`<subject>` 描述被检查/运行的对象，≤40 字符，**不带阶段、轮次、批次编号**，一个文件一个目的（ADR-0052(e)）。

<a id="evidence"></a>
## 证据与留证入口

- 演示留证：`python3 scripts/demo/capture_run.py --out <dir> --scene <场景>`；**必须给可达终态的场景**，否则时间线无状态跳变、三张代表帧取不到。
- 整链回归按 `episode_runner` 的 `report.json` 判定，不解析日志；`INFRA`（`ready=false` / `air_hover_timeout` / watchdog）与 `FAIL`（任务没打成）分开标注——`air_hover_timeout` 是已知**偶发** infra，先重跑一次再判定。
- 证据根默认 `<repo>/experiments`；`--experiments-root` 只改**读/写位置**，不改判定逻辑。

<a id="discipline"></a>
## 纪律：测试基线**不得跟随 `HEAD`**

写"改动前 vs 改动后"的回归时，基线**必须钉成常量 rev**，不能取 `HEAD`：

```python
BASELINE_REV = 'b627043'  # 改动入库前的最后一次提交
r = sub('git -C %s show %s:%s > %s' % (ROOT, BASELINE_REV, REL_PATH, tmp))
if r.returncode != 0:
    pytest.skip('git 里取不到基线 %s' % BASELINE_REV)  # 跳过要**说明**，不静默通过
```

`test_gazebo_vehicle_visuals.py` 从固定提交展开车与目标模型，检查展示改动和车体物理字段。

**恒真的守卫比失败的守卫更危险**：它看起来一直在跑，其实什么都没守。基线钉常量后入库不再改变基线语义；取不到 rev 时 `skip` 并打印原因。
