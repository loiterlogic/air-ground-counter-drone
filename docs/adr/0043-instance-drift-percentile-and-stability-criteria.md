<a id="top"></a>
# 稳定性主判据的分位数选择：p50 而非 p90

> **结论**：实例漂移主判据取 **`instance_drift_p50 ≤ 0.15 m`**（= 0.6 个证据层格宽）；p90 保留为**诊断**、不进 verdict，因为它量到的是「最小的那批实例的抖动」。

## Status

accepted（2026-11-11）

## 背景

[ADR-0042](0042-point-uncertainty-arbitrary-resolution-and-reachability.md#top) 把稳定性主判据换成三条空间量后，其中 `instance_drift_p90 ≤ 0.25 m` 多次实测全部未通过，而另外两条稳定通过。候选改法有两条（按预登记纪律须新任务 + 新预登记）：按实例尺度归一 `drift / √cells`，或改用 p50。用户裁定采纳第二条。

## 决策

### (a) 主判据 = p50

`instance_drift` 主判据从 **p90 ≤ 0.25 m** 改为 **p50 ≤ 0.15 m**；p90 保留为**诊断**（不进 verdict），与 `delta_p99` 同样处理。

### (b) 为什么 p90 是错的分位数

p90 被**少数大实例的边缘翻转**支配：

- 实例中心 = 该实例全部足迹格的**平均**；
- 一个约 2300 格的实例，边缘翻 80 格 ⇒ 质心移动约 0.23 m（≈ 旧门限本身）；
- 而边缘翻转是深度噪声的**正常现象**：单帧 `|Δocc|` 约 130 格，分散到约 30 个实例 ⇒ 每实例每帧约 4 格翻转，**必然持续发生**。

于是 p90 量到的总是「最小的那批实例的抖动」，与整体稳定性无关：实测连通域数在帧间从 23 变到 35（大障碍被切碎），p90 随之大幅跳变。**p50 回答的是「超过一半的实例抖了多少」**，那才是「实例层有没有起作用」。

### (c) 门限 0.15 m 的推导（物理，不是看结果凑）

- 证据层格宽 0.25 m ⇒ **0.15 m = 0.6 个格宽**；
- 质心估计精度受足迹格数 `n` 限制：边缘翻 `k` 格时质心约动 `k·r/n`；单帧约 4 格翻转、最小的合格实例约 10 格 ⇒ 上限约 0.4 格 = **0.10 m**；
- 取 0.15 m（留 50% 余量）：若中位位移超过 0.6 个格宽，说明超过一半的实例在帧间跳了多半格——那不是量化噪声，是实例层没起到稳定作用。

### (d) 不采用「按实例尺度归一」的理由

`drift / √cells` 让「大实例漂 1 m」与「小实例漂 0.1 m」得分相同，而规划关心的是**绝对**位移（障碍真的挪了 1 m 就得重画）；且 `√cells` 是采样论的量（估计量的标准误），用它当位移的分母会把两个不同问题混成一个数。p50 保持**米**量纲，与其余两条判据一起读时不会产生量纲混淆。

## 不做什么

- **不**同时放宽 `set_iou` 或 `boundary_jitter`：那两条稳定通过，改它们是为了「配合」而非修正，属事后凑门限。
- **不**删 p90：它是「最坏那批实例抖了多少」，定位问题时有用。
- **不**在判据未通过时事后调门限；收紧或放宽均须新预登记。

## Consequences

- **正面**：主判据与「实例层是否有效」这一真实问题对齐：p50 稳定低于门限一半，同批 p90 在旧门限附近来回——旧判据的「失败」是分位数选择造成的，不是感知变差。
- **代价 / 限制**：p50 不反映最坏实例，须与 p90 诊断并读。
- **`set_iou` 已降为诊断**（2026-11-19 用户裁定，见 [ADR-0042](0042-point-uncertainty-arbitrary-resolution-and-reachability.md#top) (h)）：它按整幅 occupied 集合算，被所有障碍的边界格翻滚稀释，与按实例 id 配对的两条判据结论不一致。门限值保留作对照，**不调整**。
- **防复活闸门**：源码层断言 verdict 必须读 `instance_drift_p50_m`、p90 不得作为判定依据且仍保留为诊断；另有「主判据**能红**」的断言（注入极端值 → 判定为 False）。把 verdict 改回 p90 会让三条测试同时红。
- **顺带修掉的脆弱点**：收到非规划层尺寸的帧时，报错文案必须说清「这是层传错了」（例如提示证据层帧应传给 `evidence_frames`），而不是只报尺寸不符。

## 代码位置

- 判据实现与诊断字段：`scripts/lib/perception_quality.py`（verdict 读 `instance_drift_p50_m`；`instance_drift_p90_m` 仅诊断）
- 防复活闸门：`scripts/checks/self/test_perception_quality_diagnostics.py`
- 上层判据集：[ADR-0042](0042-point-uncertainty-arbitrary-resolution-and-reachability.md#top)

## 参考

- 三空间量主判据的来源：[ADR-0042](0042-point-uncertainty-arbitrary-resolution-and-reachability.md#top)
- 证据层与规划层分辨率：[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#layers)
- 地图表示与量化概率：[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)
