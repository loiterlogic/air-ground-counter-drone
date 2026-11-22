<a id="top"></a>
# ground-nav-safety

## 问题

地面导航的安全层怎么分级、失联/源超龄/急停时是否真的停稳。

## 相关决策

[ADR-0010](../docs/adr/0010-safety-thresholds-and-failsafe.md#top)（安全阈值、末端失效停车与安全屏障）。

## 运行

85 个 run，85 个含 `metrics/`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261113-s19-tiers-10` | 安全分级 | `metrics/safety_tiers.json` |
| `20261013-fullchain-baseline` | 整链基线 | 整链行为 |
| `20261013-fullchain-rl` / `-gui` | RL / GUI 对照 | 整链行为 |
| `20261015-w5-r007-0` / `r008` | 失联/超龄 | 停车时序 |
| `20261120-safety-trig-precompute` | 安全层三角函数预计算改前/改后 | `metrics/safety_ab.json`：179 拍的 10 个输出字段一致，p95 从 0.0701 ms 降至 0.0178 ms |
| `20261120-brake-corridor-merge-ab` | 方向化净空并入制动扫掠改前/改后 | `metrics/safety_ab.json`：5740 + 1435 拍的 18 个输出字段 0 差异；整次 0.9298→0.8633 ms（-7.1%） |
| `20261120-lifecycle-bond-stop` | 生命周期 bond 失联停机 | `metrics/lifecycle_bond_stop.json`：清理恰好一次、5.41 s 落 UNCONFIGURED |
| `20261120-lifecycle-bond-stop-recheck` | 独立阶段跨 bond 超时仍 ACTIVE，显式清理后管理端失联只多一次停用 | `metrics/lifecycle_bond_stop.json`：`deactivate=2`/`cleanup=2`/`bond_broken=1`、4.32 s 落 UNCONFIGURED |

场景、种子与参数范围见各 run 的 `config/` 与 ADR-0010。

## 入口

- 批量跑与判定：`python3 scripts/episode_runner.py`（按 run 的 `config/` 复跑）。
- 指标：`<run>/metrics/`（安全分级、停车时序、残余位移）。

## 结论

- 源超龄即停车（r008）；不需要等待完整超时链。
- SIGKILL 后停稳 **0.849 s**、残余位移 **0.729 m**。
- 阈值与分级判据见 [ADR-0010](../docs/adr/0010-safety-thresholds-and-failsafe.md#top)。
- 方向化净空与制动扫掠合并后逐拍输出不变（含预算超限与未知格），单拍成本无退化、整次 -7%。

## 保留理由

满足 五条收录标准：被 accepted ADR-0010 引用；85 个 run 有结构化指标；结论带数字；可复现。
