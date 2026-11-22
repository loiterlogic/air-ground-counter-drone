<a id="top"></a>
# perception-map-eval

## 问题

离线感知评估（`scripts/lib/perception_quality.py`）在加了距离场复用与新报告 `performance_v1` 之后：合法输入的既有指标是否保持不变？新指标能否区分**误清障碍**、**未知障碍**、**覆盖不足**？评估成本变化多少？

## 相关决策

[ADR-0060](../../docs/adr/0060-static-navigation-performance-metrics.md#perception)（`performance_v1` 的分母与支持范围）、[ADR-0042](../../docs/adr/0042-point-uncertainty-arbitrary-resolution-and-reachability.md#top)（任意分辨率与可达性）、[ADR-0039](../../docs/adr/0039-occupied-evidence-lifecycle-and-support-gates.md#top)（占据证据生命周期）。

## 运行

```
python3 scripts/temp/perception_ab.py --map yard --out /tmp/pq_clean.json
python3 scripts/temp/perception_ab.py --map yard --noise 0.01 --out /tmp/pq_noise.json
python3 scripts/temp/perception_ab.py --map yard --mixed-scale --out /tmp/pq_mixed.json
python3 scripts/temp/perception_ab.py --map yard --occupied-as-free 2000 --out /tmp/pq_asfree.json
python3 scripts/temp/perception_ab.py --map yard --occupied-unknown 2000 --out /tmp/pq_unk.json
```

台架源码随 run 归档在 `20261120-offline-ab/config/perception_ab.py`（`scripts/temp/` 用完删除）。

固定真值距离场复用（改前 `/home/chen/AGC/build/static-navigation-perf-baseline.LVTQwr/scripts/lib/`
→ 仓库同路径）的隔离 A/B：

```
python3 experiments/perception-map-eval/20261120-static-truth-distance-ab/config/run_ab.py --reps 3 \
  --out experiments/perception-map-eval/20261120-static-truth-distance-ab/metrics/static_truth_field_ab.json
python3 experiments/perception-map-eval/20261120-static-truth-distance-ab/config/analyze.py
```

## run 表

| run_id | 用例 | 结论指向 |
|---|---|---|
| `20261120-offline-ab` | clean / noise / mixed / as_free / unknown | `metrics/offline_ab.json` |
| `20261120-static-truth-distance-ab` | sparse_survey→sparse_map；13 个证据层/规划层用例（证据层回退、相机裁剪、空/变化掩码、尺度不一致） | `metrics/summary.md`、`metrics/static_truth_field_ab.json` |

## 结论

- 旧指标（coverage / false_positive / iou / area_ratio / fp 距离 / truth_cells / unobserved_truth）五个用例**逐值一致**。
- 新指标可分辨：误清 2000 格 → `occupied_as_free_rate` 0 → 0.0986；改未知 2000 格 → `occupied_unknown_rate` 0.1179 → 0.2156 且 `occupied_as_free_rate` 保持 0；`known_coverage` 0.85 → 0.8376。
- 混合尺度批次：改后判 `geometry_source=unavailable`（改前硬算），耗时 0.75 s vs 5.10 s。
- 距离场复用（`20261120-static-truth-distance-ab`，两个实现各自独立子进程、同一份 NPZ 输入）：13 个用例完整 `evaluate()` 返回**逐值相同**，含 `performance_v1`、分母与全部 null 位置；墙钟与 CPU 合计下降 **27.4%**（稳态帧归一 0.460 → 0.334 s/帧），几何层距离场重建 181 → 106 次。证据层峰值 RSS **升高 8.2 MB**（400×400 距离场常驻），规划层回退不变。
- `20261120-offline-ab` 的 peak RSS（约低 5 MB）在同一进程先后载入两份实现、head 先跑的条件下测得，进程峰值只增不减，故**不能用于归因**；RSS 结论以隔离子进程的 `20261120-static-truth-distance-ab` 为准。
- 在线构图 / DDS 时延不属本 A/B 的测量范围，数值见 `experiments/perception-grid-footprint/20261120-distance-field-timing`（`map_adapter` DEBUG，不含传输时延）；不得把上述离线收益当作在线收益。

## 保留理由

保留合成输入、改前改后实现快照和原始指标，供 ADR-0060 草案复核。
