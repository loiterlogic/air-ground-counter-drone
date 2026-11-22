<a id="top"></a>
# perception-grid-footprint

## 问题

在线感知栅格（`map_adapter`）把**本车车体**从证据层排除时，清的格是否恰好是车体矩形内的格？朝向变化、贴地图边界、位姿过期三种情况下是否仍正确？每拍构图与发布各花多少时间？

## 相关决策

[ADR-0058](../../docs/adr/0058-perception-map-self-filter.md#top)（自车排除：清成未知、位姿过期不清）、[ADR-0060](../../docs/adr/0060-static-navigation-performance-metrics.md#top)（构图 / 发布耗时单列）、[ADR-0035](../../docs/adr/0035-perception-map-representation-and-unknown-policy.md#top)（两层分辨率整数倍）。

## 运行

```
# 1) 派生非方形地图几何（方形图会掩盖历史上的索引错误）
python3 -c "import yaml,pathlib; pathlib.Path('/tmp/agc-mapfoot/derived_map.yaml').write_text(yaml.safe_dump(dict(origin_x=-50.0,origin_y=-30.0,resolution=0.5,size_x=100.0,size_y=60.0)))"

# 2) 起 map_adapter（DEBUG 才有 rebuild_ms / publish_ms）+ 探针
source /opt/ros/jazzy/setup.bash && source install/local_setup.bash
python3 scripts/temp/map_footprint_probe.py /tmp/agc-mapfoot
```

从归档的两层 NPZ 和 DEBUG 日志生成联合报告：

```bash
run=experiments/perception-grid-footprint/20261120-distance-field-timing
python3 scripts/lib/perception_quality.py --map yard --frames "$run/log/frames.npz" \
  --evidence-frames "$run/log/evidence_frames.npz" --map-timing-log "$run/log/map_adapter.log" \
  --json build/perception_distance_field_report.json
```

该回放的地图来源标为未验证，合成障碍只用于验证计时和距离场分组。联合报告读取了 83 条计时日志，其中 5 拍规划图内容变化、4 拍距离场重算。日志事件分组与探针的输入阶段分组分别保留。

## run 表

| run_id | 场景 | 结论指向 |
|---|---|---|
| `20261120-self-filter-timing` | 非方形图 100×60 @0.5，4 个位姿阶段 | `metrics/self_filter_timing.json` |
| `20261120-distance-field-timing` | 方形图 100×100 @0.5，静止相机 + 静止合成障碍，4 个掩码阶段 | `metrics/distance_field_timing.json`、`metrics/performance_v1.json` |
| `20261120-map-tick-segment-profile` | 非方形图 200×120 规划层 / 400×240 证据层，5 个掩码阶段 × {订阅 on, 无订阅 off} × 3 次，另加零插桩 `-O2` 与产品无优化构建对照 | `metrics/map_tick_segments.json`、`metrics/report.md` |
| `20261120-sparse-map-cpu-attribution` | **`sparse_survey` 实际使用的 `sparse_map`**（100×100 m → 200×200 规划层 / 400×400 证据层），5 层点数 441→32 292 × {订阅 on, 无订阅 off, 零插桩 plain} × 3 次 + 产品无优化构建 2 次，10 Hz 输入 + 15 s 预热 + 逆序对照 | `metrics/per_tier.json`、`metrics/summary.json`、`metrics/report.md` |
| `20261120-static-map-buffer-reuse-ab` | `sparse_map` 上的静态建图数组与证据快照复用 A/B。性能包含有订阅、无订阅和持续负载对照。内容对拍包含常规三组、零插桩一组和衰减一组 | `metrics/diff-*.json`、`metrics/analysis.json`、`metrics/report.md` |
| `20261121-static-map-decay-stamp-alignment` | 同上 A/B 的 `decay` 档复验。单次运行按完整 ROS 时间戳配对三话题，跨构建按拍号对拍并用重建日志核对相位 | `metrics/diff-*.json`、`metrics/audit-old-*.json`、`metrics/analysis.json`、`metrics/report.md` |

## 结论

- 4 个阶段逐格精确匹配：车体矩形内 36 / 32（45°）/ 42（贴边）格全部清成未知，矩形外静态障碍全部保留。
- 位姿过期 1.2 s 时不清格（仅 1 格上轮残留）。
- 按规划图内容 `changed` 分组，`rebuild_ms` 的 p50 为 8.212 / 7.035，`publish_ms` 的 p50 均约 14.6。该日志字段对应内容是否变化，距离场重算和占据变化方向需要单独标记后复验。
- `20261120-distance-field-timing` 完成了那次复验：`changed` 与 `distance_field_rebuilt` **确已分离**（83 帧里 `changed=1 且未重算` 2 帧、`重算但 changed=0` 1 帧）。冷启动 `risk_initialized=1`；掩码不变阶段 `changed=0` 且 `distance_field_rebuilt=0`；只新增 `occupied_added=4` 格、只移除 `occupied_removed=4` 格，两者各触发一次重算。距离场重算帧 `rebuild_ms` p50 为 8.21 / 11.62 / 11.94 ms（冷启动 / 新增 / 移除），常态帧 5.3–6.6 ms；`publish_ms` p50 10.70 / 12.39 / 13.37 ms。两层 NPZ 各 80 帧可离线回放。
- 按原始 `map_adapter.log` 的重算标记汇总，79 个未重算拍的构图和发布中位数分别为 6.099 ms、12.529 ms，且发布段在 79 拍均较长。发布段包含逐格元数据构建与 ROS 发布调用，现有计时无法分摊两者的成本。足迹证据回调与接收端延迟在该计时窗口之外。

- `20261120-map-tick-segment-profile` 使用 100×60 m 非方形静态台架、5 Hz 与 `-O2`。有订阅时整拍墙钟 p50 **2.581 ms**、p95 **3.056 ms**（432 拍），证据回调 p50 **0.185 ms**（1599 帧）。逐拍按组求和后，元数据构建 p50 **1.023 ms**（占整拍 p50 的 39.7%）、ROS 发布调用 0.690 ms、构图 0.687 ms。取消订阅后整拍 p50 降至 2.140 ms，主要差值位于 `cell_meta` 的发布调用（0.552 → 0.148 ms）。12 拍重算距离场，重算段 p50 0.313 ms。
- 该 run 的 **5.12 ms/拍** 是同组整轮进程 CPU 总量除以地图拍数，包含其它回调与线程。单拍回调 CPU 分布及执行器和 DDS 的独立成本仍缺测。零插桩的整轮进程 CPU p50 为 `-O2` 0.720 s、现有无优化构建 1.980 s。分段时延适用于 441–882 点的合成负载和上述构建、地图尺寸。

- `20261120-static-map-buffer-reuse-ab` 的常规和零插桩组共 720 拍通过对拍。旧衰减组有 1 拍规划图与晚约 0.102 s 的证据图及元数据配在一起，另有 7 拍 `confidence` 超出 `1e-5` 容差。新一轮复验确认旧探针按到达顺序配对会产生跨拍错配。[旧采集记录](20261121-static-map-decay-stamp-alignment/metrics/audit-old-decay-head-1.json)
- 衰减复验纳入的六次运行共采到 1080 个完整发布拍。按拍号比较的三对 A/B 中，规划层 **540 拍逐格一致**，重建日志中的序号、哈希、已处理帧数及占据衰减与恢复序列一致。证据层有 1 拍差异，在同构建对照的同一拍也出现。`confidence` 超差为 **3/540 拍**，六组同构建两两比较合计 **10/1080 拍**，两者最大绝对差均为 0.10538。这些超差集中在前 4 拍，样本中包含无法反解为整数命中次数的值。复验未发现可归因于缓冲复用的内容回归。[衰减复验数据](20261121-static-map-decay-stamp-alignment/metrics/analysis.json)
- `last_seen_s` 的 `-1` 和 `0` 哨兵一致，同拍正值符合比例检查，实测绝对差最大约 0.1004 s。发布值使用每次运行的帧率估计换算，复验单列绝对差与比例结果，未独立恢复逐格整数帧龄。[逐拍记录](20261121-static-map-decay-stamp-alignment/metrics/diff-ab-2.json)
- 数组分配中位数从 0.170 ms（有订阅）或 0.862 ms（无订阅）降至约 0.001 ms，证据层发布拷贝段减少约 0.007–0.008 ms。整拍墙钟 p50 分别下降 **10.1%** 和 **24.4%**，持续 L5 档下降 **1.2%**。稳定 RSS 增加 1580 KiB（主组）、1292 KiB（持续负载）、1252 KiB（零插桩）及 3968 KiB（无订阅）。`derive` 段中位数增加 0.036 ms，成因待查。
- `20261120-sparse-map-cpu-attribution` 在完整 `sparse_survey` 静态地图和 10 Hz 合成输入下，地图拍墙钟的各档 p50（三次 run 平均）为 **3.71–5.41 ms**。五档的前四个耗时段均为 `cell_meta` 发布调用、证据层快照、逐格元数据填充及数组分配。在 441 点与 32 292 点档，两端合计分别占 77.7% 和 72.2%。在同一固定格数下测得的是热点排序，格数缩放关系尚未测量。
- 足迹回调从 441 点到 32 292 点的墙钟 p50（三次 run 平均）由 **2.70 ms** 增至 **4.58 ms**。低点数端 `carve` 和 `decay` 合计占 95.3%，高点数端实例处理与逐点落格合计占 48.6%。这一结果对应零拒点、固定画幅、一个静态障碍一个实例的输入。
- 同一 12 s 窗口中，已计时回调占进程 CPU 的 **76%–92%**。441 点与 32 292 点档的主线程未覆盖时间分别为 0.023 s 和 0.216 s，占各自进程 CPU 约 2% 和 16%。其它线程的 CPU 独立核算。主线程未覆盖时间尚无执行器、DDS 和日志的分项证据。`cell_meta` 的 5.05 ms p50 是消息头时间戳到订阅回调的延迟，也包含打戳后、调用 `publish()` 前的构建及先行发布。
- 441 点档比 32 292 点档的地图拍 p50 高约 **1.4–1.9 ms**。逆序和单层隔离对照均观察到差距。最大的分段差异出现在元数据分配，分配器阈值对照也改变了该段耗时。分配历史和各项系统开销尚未独立控制，证据支持分配器敏感性。

## 保留理由

保留 ADR-0058 的在线坐标复验证据和 ADR-0060 的构图、发布分段计时，以及
"回调 CPU 与进程其它线程 CPU 分开计量"在完整 `sparse_survey` 地图上的复核证据。
