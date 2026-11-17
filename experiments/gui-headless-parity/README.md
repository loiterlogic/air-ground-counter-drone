<a id="top"></a>
# gui-headless-parity

## 问题

GUI（GPU 渲染）与 headless 的结果是否等价；GPU-GUI 对实时因子与任务指标的影响有多大。

## 相关决策

[ADR-0021](../docs/adr/0021-gui-headless-equivalence.md#top)（GUI/headless 等价、确定性探针与平台冻结）。

## 运行

58 个 run，57 个含 `metrics/`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261025-w8-gui-headless-pilot` | GUI/headless pilot | `metrics/gui_headless_pilot.json` |
| `20261025-w8-gpu-gui-diag-p1-g-01…` | GPU-GUI P1 诊断 | RTF / 率类散布 |
| `20261025-w8-gpu-gui-diag-p2-g-01…` | GPU-GUI P2 诊断 | RTF / 率类散布 |
| `20261026-w8-p1-determinism-probe` | 确定性探针（并入自 `w8-p1-determinism-probe`） | `metrics/probe.json` |

场景、种子与参数范围见各 run 的 `config/` 与 ADR-0021。

## 入口

- 等价核验：`python3 scripts/demo/compare.py <gui-run> <headless-run>`。
- 预登记：`experiments/gui-headless-parity/preregistration/gui-headless-equivalence.json`（从 p1-2 迁移保留）。
- 判定规则与四类结论见 ADR-0021。

## 结论

- 等价门结论：`not_evaluable_as_specified`（不判等价）。
- pilot active FCO Δ：P1 **−0.0660**（CI −0.234..+0.103）、P2 **−0.0268**（CI −0.123..+0.069）。
- GPU-GUI 后 RTF Δ：P1 **−0.0067**、P2 **−0.0084**；率类散布大，P1 率类 n≈1256/模式，两场景 `feasible=false`。
- 结论与证据小节见 [ADR-0021](../docs/adr/0021-gui-headless-equivalence.md#top)。

## 保留理由

满足 ADR-0051(c)：被 accepted ADR-0021 引用；预登记 + 57 个指标 run；结论带数字与可行性判定；可复现。