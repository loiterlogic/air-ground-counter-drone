<a id="top"></a>
# air-tracking-metrics

## 问题

空中跟踪误差用什么指标度量、判据怎么定；α/β 指标在真实跟踪链上是否可区分。

## 相关决策

[ADR-0009](../docs/adr/0009-perception-truth-derived-and-vision-path.md#top)（感知口径与跟踪误差）。

## 运行

5 个 run，5 个含 `metrics/`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261104-alpha-beta-0` | α/β 指标对照 | `metrics/alpha_beta_mc.json` |
| `20261104-n4-ideal` / `n4-nominal` / `n4-stress` | 理想/标称/压力三档 | 跟踪误差 p95 与延迟 |
| `20261104-n4-acceptance` | 验收 | 同上 |

场景、种子与参数范围见各 run 的 `config/` 与 ADR-0009。

## 入口

- 指标产物：`experiments/air-tracking-metrics/<run_id>/metrics/alpha_beta_mc.json`。
- 取证工具：`python3 scripts/tracking/track_err_probe.py`（只读订阅，不参与控制）。
- 同口径 C++ 单测：`src/agc_perception/test/test_alpha_beta.cpp`。

## 结论

- 跟踪误差 p95 在三档场景饱和在 ≈0.10 m，受 `standoff_follower.max_step_m=0.1` 限幅；p95 不再区分场景。
- 有效判据改为 **hold 次数**与**观测延迟**；延迟 p50 在三档分别为 0.012 / 0.224 / 0.316 s。
- 结论与代码落点见 [ADR-0009](../docs/adr/0009-perception-truth-derived-and-vision-path.md#top)。

## 保留理由

满足 ADR-0051(c)：被 accepted ADR-0009 引用；run 有结构化指标；结论带数字；可复现（config + 工具）。