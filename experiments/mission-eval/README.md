<a id="top"></a>
# mission-eval

## 问题

任务级验收怎么判、整链覆盖矩阵怎么建、哪些轴其实没有执行。

## 相关决策

[ADR-0018](../docs/adr/0018-acceptance-and-coverage-matrix.md#top)（验收判定与整链覆盖矩阵）；产物与证据 [ADR-0006](../docs/adr/0006-experiment-artifacts-and-evidence-discipline.md#top)。

## 运行

1723 个 run，1718 个含 `metrics/`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261016-w6-r025-0` | 五问同 run 探针 | `coverage_matrix.md` / `same_run.json` |
| `20261016-w6-r026-0` | 场景轴载体核查 | `metrics/r026.json` |
| `20261016-w6-r031-0` | 三层判定与 ABI | `metrics/r031.json` |
| `20261016-c9-resetfail-0` | 复位失败 | 失败判据 |

场景、种子与参数范围见各 run 的 `config/`（含 `scene_manifest.json`、`workspace_fingerprint.json`）。

## 入口

- 批量跑：`python3 scripts/episode_runner.py`（按 `config/episode_id.txt` 与场景 manifest 复跑）。
- 覆盖矩阵：`<run>/coverage_matrix.md`；静态核验 `check_coverage_matrix.py`。

## 结论

- 覆盖矩阵按 `backend / mode × 各轴` 逐格标 `covered / uncovered / not_applicable` + 证据出处；**未执行轴一律标 uncovered**，不以命名推定已覆盖。
- 「名义 12 场景」可能只是少量配置变种：`dynamic` 无障碍驱动、`s06/s07` 无 drop/fov 参数等问题已如实登记。
- r025 在同一 run 回答全部 5 问；r031 验证三层判定、缺 summary、空集合、报告三层全过与 9 消息 ABI。
- 判据与边界见 [ADR-0018](../docs/adr/0018-acceptance-and-coverage-matrix.md#top)。

## 保留理由

满足 ADR-0051(c)：被 accepted ADR-0018 引用；有覆盖矩阵与结构化 metrics；结论可复核；run 数量大但按问题归档。