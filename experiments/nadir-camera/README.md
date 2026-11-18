<a id="top"></a>
# nadir-camera

## 问题

机载正下视（nadir）相机臂是否真的出图；默认臂与新臂的帧率/帧数差多少。

## 相关决策

[ADR-0035](../../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)（nadir 相机能力）。

## 运行

9 个 run，4 个含 `metrics/`。关键 run：

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261104-nadir-arm-a-default` / `-probe` | 默认臂 `gz_x500` | 0 帧 / 45 s |
| `20261104-nadir-arm-b1` / `b2` / `b3` | 新臂 `gz_agc_x500_nadir` | 812 帧 / 45.0 s |
| `20261104-nadir-arm-b-nadir` | 下视臂汇总 | 中位 25.7 Hz |

场景、种子与参数范围见各 run 的 `log/`、`metrics/` 与 ADR-0030。

## 入口

- 探针输出：`<run>/probe-stdout.txt` / `probe-rc.txt`。
- 帧计数与帧率：`<run>/metrics/`。
- 相机口径与臂配置见 ADR-0030。

## 结论

- 默认臂 `gz_x500`：45 s 内 **0** 帧（话题在，但没有帧）。
- 新臂 `gz_agc_x500_nadir`：45.0 s 内 **812** 帧，中位 **25.7 Hz**。
- 相机口径：1152×1152、@130°、@10 Hz。
- 判据：先验「有帧」再看「话题存在」。

## 保留理由

满足 五条收录标准：被 accepted ADR-0030 引用；有帧级 metrics 与探针日志；结论带数字；可复现。