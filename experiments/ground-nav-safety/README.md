<a id="top"></a>
# ground-nav-safety

## 问题

地面导航的安全层怎么分级、失联/源超龄/急停时是否真的停稳。

## 相关决策

[ADR-0010](../docs/adr/0010-safety-thresholds-and-failsafe.md#top)（安全阈值、末端失效停车与安全屏障）。

## 运行

75 个 run，75 个含 `metrics/`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261113-s19-tiers-10` | 安全分级 | `metrics/safety_tiers.json` |
| `20261013-fullchain-baseline` | 整链基线 | 整链行为 |
| `20261013-fullchain-rl` / `-gui` | RL / GUI 对照 | 整链行为 |
| `20261015-w5-r007-0` / `r008` | 失联/超龄 | 停车时序 |

场景、种子与参数范围见各 run 的 `config/` 与 ADR-0010。

## 入口

- 批量跑与判定：`python3 scripts/episode_runner.py`（按 run 的 `config/` 复跑）。
- 指标：`<run>/metrics/`（安全分级、停车时序、残余位移）。

## 结论

- 源超龄即停车（r008）；不需要等待完整超时链。
- SIGKILL 后停稳 **0.849 s**、残余位移 **0.729 m**。
- 阈值与分级判据见 [ADR-0010](../docs/adr/0010-safety-thresholds-and-failsafe.md#top)。

## 保留理由

满足 ADR-0051(c)：被 accepted ADR-0010 引用；75 个 run 有结构化指标；结论带数字；可复现。