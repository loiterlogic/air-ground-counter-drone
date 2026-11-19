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
| `s19-irregular` | `irregular` 机体峰值实测 | `traj-s19.csv`（机体真值 30 Hz，巡游段水平峰值 0.564 / 0.622 m/s） |
| `render-test-software` | 渲染回退 | 不作为结论证据 |

场景、种子与参数范围见各 run 的 `config/`（若有）、`console.log` 与 ADR-0031。

## 入口

- GUI 证据：`<run>/shot-*.png`、`gui-ledger.txt`、`start-time.txt` / `end-time.txt`。
- 运行日志：`<run>/capture.log` / `console.log`。
- 速度体制与包络定义见 ADR-0031。
- `s19-irregular/traj-s19.csv`：目标机真值位姿（`t` 为墙钟 epoch 秒、30 Hz）。峰值速度用**中心差分**在**巡游段**（`z > 0.9·z_max`）上算——爬升段会被算成"速度"，必须切掉。

## 结论

- 观测窗口：**1100 帧 / 36.65 s**。
- 驻留包络 `envelope_m = **2.622**`。
- 三主体速度体制与目标运动规则见 [ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#top)。

## 保留理由

满足 五条收录标准：被 accepted ADR-0031 引用；有 GUI 证据与包络数字；可复现；虽无 `metrics/`，但结论与截图/日志可核。