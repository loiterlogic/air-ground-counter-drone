<a id="top"></a>
# rl-training

## 问题

RL 训练能否闭环；协同臂与非协同臂的任务指标差多少。

## 相关决策

[ADR-0022](../../docs/adr/0022-research-propositions-and-decision-rule.md#top)（裁定记录与出口闭合）；训练与任务验收背景见 [ADR-0011](../docs/adr/0011-interception-and-fire-control.md#top)。

## 运行

43 个 run，42 个含 `metrics/`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261019-w7-core-final` | 协同臂终局 | `INTERCEPT_CONFIRMED` |
| `20261019-w7-rl-b-181545-9679` | 非协同臂 | FCO / 成功率 |
| `20261019-w7-baseline-0001` / `w7-regress-rl-0001` | 基线/回归 | 对照 |

场景、种子与参数范围见各 run 的 `log/`、`metrics/` 与 ADR-0023。

## 入口

- 批量训练/评估：`python3 scripts/episode_runner.py`（按 run 的配置复跑）。
- 指标：`<run>/metrics/`（终态、FCO、成功率）。

## 结论

- 协同臂 **20/20** `INTERCEPT_CONFIRMED`；非协同臂 **18/20**。
- FCO：**0.155**（协同）vs **0.083**（非协同）。
- 成功率：**15/20** vs **19/20**。
- 出口闭合与裁定见 [ADR-0022](../../docs/adr/0022-research-propositions-and-decision-rule.md#top)。

## 保留理由

满足 五条收录标准：被 accepted ADR-0023 引用；43 个 run 有 metrics；结论带数字；可复现。