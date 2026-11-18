<a id="top"></a>
# 实验产物、证据与收录标准

> **结论**：实验产物只落一个根、按 campaign → run 两层组织；run 身份唯一且可复现，证据不可变归档；只有满足五条收录标准的 campaign 才留在仓库，且必须有 README。

## Status

accepted（2026-11-02）

## 决策

### (a) 唯一落点与目录结构

所有实验产物只落 `experiments/`，按 campaign → run 两层组织：

```
experiments/<campaign>/<run_id>/
  ├── config/ 本次参数快照（必需，可复现）
  ├── bag/ ros2 bag
  ├── log/ 运行日志 / run logger 输出
  ├── metrics/ 结构化指标（含 shield_infeasible_rate、reset_failure_rate）
  └── figures/ 出图
```

**禁止**在其它任何位置写实验产物。每次 run 必须落 config 快照 + git commit hash。

### (b) run_id 唯一不可覆盖

- `run_id` = `<YYYYMMDD>-<scenario>-<seed>-<HHMMSS>-<rand4>`，保留 `-<scenario>-<seed>` 子串以兼容既有 glob 定位。
- run 目录以 `fs::create_directory` **独占创建**（已存在即失败）：先建 campaign 父目录，再独占创建；失败置 `dir_ok_ = false`，`main` 退出码 2，**不重写**已有 `summary.json`。
- `run_id_override` 只替换目录名（供「已有目录 → 拒写」验证），独占创建仍拒绝已有目录。
- campaign 的 `run_id` = `<YYYYMMDD>-<campaign>-<HHMMSS>-<rand4>`。
- 临时文件名追加唯一 token（时刻 + 进程 + 随机），避免并发 / 重复 run 互相覆盖。

### (c) 运行身份

- **`episode_id`**：`run_logger` 订 `/agc/task/episode`（`std_msgs/Int32`，transient_local，由 `task_manager` 在 start 成功后发布）；收到后写 `config/episode_id.txt`，summary 增 `episode_id` 键。未收到记 `null`，不以 0 冒充。
- **展开参数**：`params_applied.yaml`（launch 单一注入的合并后参数）+ `scene_manifest.json` 拷入 `config/`。
- **代码身份**：`git_head.txt` / `git_status_porcelain.txt` / `git_diff.patch` / `git_untracked.txt`；`workspace_fingerprint.json` 含 `fingerprint_sha256`、`diff_sha256`、`status_entries`、`dirty`。dirty 工作区非禁跑，但 run 可据此重建。
- **工具链与世界哈希**：`toolchain_world.json` 含 `ROS_DISTRO`、`gz sim --versions`、code root、`git_head`、可选 PX4 `px4_root` / `px4_head`、世界模型路径与 `world_sha256`；缺失记 `null`。

### (d) runner 校验同一 run 关联

`episode_runner` 以 glob `*-<scenario>-<seed>*/metrics/summary.json` 收集 summary，按 `mtime >= 本 episode 墙钟起点 − 1.0` 过滤取最新，再以 `run_id` 含 `-<scenario>-<seed>-` 记 `same_run_verified`。就绪用**有界轮询** `wait_ready`（`/agc/task/start` 服务就绪为门槛），随后仅有界稳定窗口收集 `/clock` 起点。

### (e) campaign 归属

campaign 汇总报告 `report.{json,md}` 落 campaign run 的 `metrics/`（不写 run 根）；报告含 `run_references`，逐 episode 引用 `run_id` + `config/scene_manifest.json` / `config/params_applied.yaml`。

### (f) 证据不可变归档 + 入库 manifest

- **入库 manifest** `config/evidence_manifest.json`：逐产物 `path` / `type` / `size` / `sha256`；运行身份 `campaign` / `run_id` / `episode_id` / `git_commit` / `backend`（缺失记 `null`）；生成器版本；访问位置与保留期。manifest **不含自身哈希**（`self_excluded` 显式标注）。
- **本地不可变归档** `experiments/_archive/<campaign>/<run_id>.tar`（只读）：成员路径以 `<run_id>/` 为前缀，`uid/gid/uname/gname` 归一；`.tar.sha256` 记哈希；归档与侧车置 `0444`；大归档不入 git。
- **跨路径取回验证**：解包到 `tempfile.mkdtemp` 另一路径并逐文件哈希比对，结果落 `<run_id>.tar.retrieval.json`；`mismatches` 非空即失败。
- **保护现有证据**：生成 manifest + 归档是新增产物，不改写 run 内既有文件；已存在默认 skip，`--force` 才重建。

### (g) 保留与回收

- 产物长期只增不减，回收策略由 `scripts/tools/reclaim_evidence.py` 执行：**默认 dry-run**，`--apply` 才删。
- **不可删清单**：被文档 / 代码引用的 run；`_archive/` 与验收证据 campaign；带完整证据链（`metrics/summary.json` + `config/scene_manifest.json`）的 run；未授权 campaign。
- 读不到 `result.json` 时归入**保护**而非回收（读不到 ≠ 失败）。
- `demo/` 是演示产物，可回收；需要留证时重跑 capture。

### (h) campaign 命名

- 格式 `^[a-z][a-z0-9]*(-[a-z0-9]+)*$`，长度 2–32；语义主题，禁止阶段 / 轮次 / 批次编号与泛词。
- 一个 campaign 只回答一个问题；同题变化场景 / 种子 / 参数体现为不同 run。
- 不保留旧名别名；同题重跑需并存时用 `-YYYYMMDD` 后缀，否则替换旧目录。

### (i) 收录标准与 README

五条全满足才留：问题可复用、被 accepted ADR / 规范 / README 引用、可复现（入口 + config + manifest）、有带数字的结论、至少一个 run 有结构化指标。缺任一条：把数字移入 ADR / README 后删除 campaign。

每个保留 campaign 必须有 `experiments/<campaign>/README.md`（入库，一页以内）：问题与假设、场景 / 种子 / 参数、入口命令、run 表、带数字的结论、对应 ADR、保留理由。

`experiments/README.md` 用一张表列出全部 campaign：`campaign | 问题 | 状态 | ADR | 入口`；表与目录不一致即失败。

### (j) 据实登记

- 证据矛盾与丢失事实据实登记；不伪造 / 重建已丢失原件，不把数字改写成期望值，不声称未复核的数字「已复核」。
- 重做必须在唯一不可覆盖 run 下进行，并补齐原始日志、运行配置与产物身份。
- 完成状态由证据决定，不由声明决定。

> 操作规则正文：[实验产物规范](../conventions/实验产物规范.md#top)。

## 不做什么

- **不**在 `experiments/` 之外写实验产物；**不**重写 / 覆盖已有 run 目录。
- **不**让回收脚本默认删除；**不**让任何规则越过不可删清单。
- **不**把大 `bag/` / `log/` 直接入 git。
- **不**只写归档路径而不验证可取回；**不**让 manifest 含自身哈希。
- **不**伪造 / 重建已丢失的历史原件，**不**以旧路径名冒充复核。
- **不**保留只有原始产物、没有结论的 campaign；**不**把 `_archive/` 当保留理由。

## Consequences

- **正面**：同日同场景同 seed 不再覆盖；每 run 有身份、manifest 与可验证归档；campaign 自带问题、入口与结论；删除有明确判据。
- **代价 / 限制**：`git_diff.patch` 在工作区大量未提交时可能较大；`run_id` 含随机后缀，精确路径定位会失配；`_archive/` 为本地归档，不随 clone 分发。
- **验证**：`scripts/checks/check_experiments_layout.py` 校验命名、README、空目录与索引一致；归档 `sha256sum -c` 通过。

## 代码位置

- run 身份与 manifest：`scripts/tools/episode_runner.py`、`src/agc_task/src/run_logger.cpp`
- 归档与回收：`scripts/tools/evidence_archive.py`、`scripts/tools/reclaim_evidence.py`
- 布局门禁：`scripts/checks/check_experiments_layout.py`
- 入库白名单：`.gitignore`

## 参考

- 操作规则：[实验产物规范](../conventions/实验产物规范.md#top)
- 发布边界：[ADR-0025](0025-publishing-boundary-and-retirement.md#top)
- 契约：[#hard-constraints](0020-package-boundaries-and-runtime-topology.md#hard-constraints)、[#params](0020-package-boundaries-and-runtime-topology.md#params)
- 相关决策：[ADR-0016](0016-episode-window-and-sample-validity.md#top)、[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)、[ADR-0019](0019-lifecycle-and-startup-robustness.md#top)