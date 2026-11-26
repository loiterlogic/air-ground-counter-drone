<a id="top"></a>
# 地面单候选路径引导

## 问题

固定一条在路径构造复核中被拒的 SE(2) 候选，观察在首次复核前增加的二阶差分平滑能否救回路径，以及固定引导项能否带来增量。复用 [ADR-0048 的路径构造与复核](../../docs/adr/0048-ground-hybrid-astar-se2-planner.md#top) 和 [ADR-0057 的端到端预算](../../docs/adr/0057-ground-replan-budget-and-lifetime.md#top)。

## 固定输入与对照

- 使用 [双通道搜索归档](../ground-dual-channel-search/README.md) 中的 `single_channel` 栅格。单次搜索锁定门 0 的优先级，79 次扩展得到 331 个原始位姿，终点命中目标。栅格、起终位姿、零初速和哈希见正式试次 `config/`。
- 现行构造用于复现失败。主对照从同一条 170 位姿重采样路径开始，使用相同的二阶差分平滑。每段平移子路径按弧长对齐至原始搜索回溯，固定端点和原地旋转位置。两臂的参考权重分别为 `0.0` 和 `0.25`。碰撞守卫、每步位移上限、弹性带、回退和最终复核共用实现。
- 离线回放每臂计入共用输入、距离场、栅格引导和搜索耗时，端到端上限 3.6 s，搜索窗口 3.0 s，扩展上限 60,000，预热与弹性带共用 0.35 s。成功以截止前通过最终复核、过门 0 并到达目标为准。

## 结论

现行构造的首次复核测得角加速度 **2.07665 rad/s²**，超过 **2.0 rad/s²** 上限。降窗、未平滑重采样和原始回溯分别为 **2.07665、2.07103、2.19518 rad/s²**，全部被拒。初次三对和独立复验六对都在弹性带前复现同一组失败数值。

用独立复验的栅格和 170 位姿初值检查了两种窗口。守卫平滑在默认半宽 4 点和降窗半宽 2 点时均返回初值。随后相同的重采样产生逐位姿一致的 169 点复核输入，两者角加速度峰值均为 **2.0766517933713269 rad/s²**。170 位姿初值的峰值为 **2.0710337209976633 rad/s²**，也超过上限。

| 指标 | 二阶差分平滑，权重 0 | 二阶差分平滑，权重 0.25 |
|---|---:|---:|
| 有效完整路径 | 3/3 | 3/3 |
| 独立复验（六次运行） | 6/6 | 6/6 |
| 预计执行时长 | 29.279 s | 29.461 s |
| 路径长度 | 40.334 m | 40.340 m |
| 最大曲率 | 0.923 m⁻¹ | 0.942 m⁻¹ |
| 最小复核净空 | 0.50 m | 0.50 m |
| 端到端墙钟中位数 | 15.86 ms | 15.86 ms |

复验六次的端到端墙钟中位数为 **16.34 ms / 16.33 ms**（同机重编译后），逐次值在 `metrics/report.json`。

弧长对齐后参考最大偏差为 3.17 mm，两臂的平滑候选最大逐点偏差为 5.82 mm。两臂均完成 40 次预热且守卫零拒绝。弹性带随后均报告 `no_improvement`，最终采用通过复核的平滑候选。换序重跑时，两臂各自的输出逐位姿一致。六条输出另由 `--validate-path` 逐条通过复核。

二阶差分平滑救回了这个样例。固定引导增加约 0.182 s 预计执行时长，单夹具没有观察到增量收益。换序重复用于核对可复现性，结论的范围限于这一条候选与该参考权重。

## 复验

```bash
cmake --build build/agc_ground --target planner_replay
RUN=experiments/ground-path-guidance/20261126-ground-path-guidance-182814-c168
for ORD in unguided-first guided-first; do
  build/agc_ground/planner_replay "$RUN/config/single_channel.txt" --path-guide-comparison "$ORD"
done
build/agc_ground/planner_replay "$RUN/config/single_channel.txt" --validate-path "$RUN/metrics/guided-poses.txt"
```

| run | 记录 |
|---|---|
| `20261126-ground-path-guidance-170812-98c1` | 独立编译预检，三次换序配对复现角加速度拒绝与共同救回 |
| `20261126-ground-path-guidance-171036-c2e7` | CMake 回放试次，三次配对、六次单独复核、共同路径和完整参数快照，见 [结构化结果](20261126-ground-path-guidance-171036-c2e7/metrics/report.json) 和 [证据清单](20261126-ground-path-guidance-171036-c2e7/config/evidence_manifest.json) |
| `20261126-ground-path-guidance-182814-c168` | 独立复验：重新编译后三次同序 + 三次换序配对（共六次）、六条输出单独复核、位姿哈希与字节级指标一致性核对，见 [结构化结果](20261126-ground-path-guidance-182814-c168/metrics/report.json) 和 [证据清单](20261126-ground-path-guidance-182814-c168/config/evidence_manifest.json) |

## 保留理由

该夹具同时保留了首次复核拒绝、共同平滑救回以及相同平滑器下引导项的对照，可用来复验地面规划的失败归因和路径构造回退。正式试次留有固定输入、逐次结果和可取回的证据归档。
