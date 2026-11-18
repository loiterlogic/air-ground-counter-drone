<a id="top"></a>
# camera-ownership

## 问题

相机话题由哪台相机、哪个臂产生；「话题存在」是否等于「有帧」。

## 相关决策

[ADR-0035](../../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)（nadir 相机能力与相机归属）。

## 运行

5 个 run（`round-1`…`round-5`）。关键证据：

| 位置 | 内容 | 结论指向 |
|---|---|---|
| `round-3/evidence/camera-ownership-finding.md` | 归属判定 | 话题存在 ≠ 有帧 |
| `round-3/dataset/` | 帧级数据集 | 帧率/尺寸 |
| `round-3/t2/` | 对照记录 | 两臂差异 |

场景、种子与参数范围见各 `round-*/config/`（若有）与 ADR-0030。

## 入口

- 结论与证据：`experiments/camera-ownership/round-3/evidence/camera-ownership-finding.md`。
- 原始探针输出：各 run 的 `probe-stdout.txt` / `probe-rc.txt`。

## 结论

- 默认臂 `gz_x500`：45 s 内相机帧 **0** 帧。
- 新臂 `gz_agc_x500_nadir`：45.0 s 内 **812** 帧，中位 **25.7 Hz**。
- 相机口径：1152×1152、@130°、@10 Hz（2026-11-09 定）。
- 判据：先看帧计数与帧率，不能只看话题是否存在。

## 保留理由

满足 五条收录标准：被 accepted ADR-0030 引用；有证据文件与帧级数据；结论带数字；可复现探针。