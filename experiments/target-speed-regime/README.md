<a id="top"></a>
# target-speed-regime

## 问题

目标无人机的运动/速度体制怎么定；速度区间与驻留包络是多少。

## 相关决策

[ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#top)（目标运动规则与三主体速度体制）。

## 运行

5 个 run（`metrics/` 为 0，主要产物为 GUI 日志/截图）。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `gui-run` / `gui-verify` | GUI 观测 | 帧数/时长 |
| `s18-run2` | 速度体制对照 | 包络 |
| `render-test-software` | 渲染回退 | 不作为结论证据 |

场景、种子与参数范围见各 run 的 `config/`（若有）、`console.log` 与 ADR-0031。

## 入口

- GUI 证据：`<run>/shot-*.png`、`gui-ledger.txt`、`start-time.txt` / `end-time.txt`。
- 运行日志：`<run>/capture.log` / `console.log`。
- 速度体制与包络定义见 ADR-0031。

## 结论

- 观测窗口：**1100 帧 / 36.65 s**。
- 驻留包络 `envelope_m = **2.622**`。
- 三主体速度体制与目标运动规则见 [ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#top)。

## 保留理由

满足 ADR-0051(c)：被 accepted ADR-0031 引用；有 GUI 证据与包络数字；可复现；虽无 `metrics/`，但结论与截图/日志可核。