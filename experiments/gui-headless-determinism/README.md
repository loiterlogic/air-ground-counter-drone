<a id="top"></a>
# gui-headless-determinism

## 问题

固定 seed 下，GUI 与 headless 的执行是否确定；不确定时散布来自哪里。

## 相关决策

[ADR-0021](../../docs/adr/0021-gui-headless-equivalence.md#top)（GUI/headless 等价、确定性探针与平台冻结）、[ADR-0029](../../docs/adr/0029-continuous-validation-layers.md#gui)（GUI 取证）。

## 运行

关键 run 见下表。

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261026-w8-p1-probe-headless-01` / `-11` | headless 重复探针 | 执行级散布 |
| `20261026-w8-p1-probe-s15-headless-01` / `-02` | s15 重复 | 执行级散布 |
| `20261026-w8-p1-redo-r2-03`（并入自 `w8-p1-redo`） | 重跑探针 | `metrics/probe.json` |
| `20261120-sparse-static-gui-probe` | `sparse_survey` 解析出的静态 `sparse_map`，另设 yard 画面对照 | `metrics/probe_summary.json`、`metrics/fov_check.json`、`metrics/series_compare.json` |

场景、种子与参数范围见各 run 的 `config/evidence_manifest.json` 与 ADR-0021。

## 入口

- 复跑：`python3 scripts/episode_runner.py`（按 `config/evidence_manifest.json` 的参数）。
- 判定对照：`python3 scripts/demo/compare.py <gui-run> <headless-run>`。

## 结论

- 固定 seed 仍存在**执行级散布**；不能把「同 seed」当作确定性的充分条件。
- 等价门结论是 `not_evaluable_as_specified`：现有样本量/散布下无法按预登记规则判定等价。
- 静态 `sparse_map` 实测俯视请求与相机回读一致，浅背景下的 `skyband` 高于旧探针阈值。圆柱地标的原始估计为 90.782° 与 61.390°。后续平面标定板实测 90.086° 与 60.056°，也复核了相机请求及实体到达引起的像素变化。[位姿与投影标定](../gui-camera-pose-calibration/README.md#top)
- 模式等价探针指标与判定见 [ADR-0021](../../docs/adr/0021-gui-headless-equivalence.md#top)。

## 保留理由

满足 五条收录标准：被 accepted ADR-0021 引用；有 `metrics/probe.json`；结论带判定与散布事实；可复现。
