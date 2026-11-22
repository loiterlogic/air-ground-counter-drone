<a id="top"></a>
# gui-camera-pose-calibration

## 问题

`scripts/demo/capture_run.py` 的 `probe_topdown` 改成从 `/gui/camera/pose` 回读位姿后，
能否在**浅背景世界**消除 `skyband` 判据的假阴性；以及固定视口下两个 FOV 配置的测量误差
中，有多少来自视场定义、多少来自地标识别；静态场景里"迟到的像素变化"是相机请求引起的
还是实体到达引起的。

## 相关决策

[ADR-0029](../../docs/adr/0029-continuous-validation-layers.md#gui)（GUI 取证与显示相机位姿回读）、
[ADR-0021](../../docs/adr/0021-gui-headless-equivalence.md#top)（GUI/headless 等价与渲染证据）、
[ADR-0049](../../docs/adr/0049-sparse-map-and-dense-map-negative-control.md#top)（`sparse_map` 与场景键派生）。

## 运行

```
python3 config/pose_probe.py worldgen --out .
python3 config/pose_probe.py probe    --out runs/probe-a --label a
python3 config/pose_probe.py sweep    --out runs/sweep
python3 config/pose_probe.py calib    --out runs/calib-90 --world-key calib90 --nominal-hfov 90
python3 config/pose_probe.py calib    --out runs/calib-60 --world-key calib60 --nominal-hfov 60
python3 config/pose_probe.py timeline --out runs/tl-idle  --mode idle
python3 config/pose_probe.py timeline --out runs/tl-request --mode request --request-at 25
python3 config/pose_probe.py timeline --out runs/tl-marker-late --mode marker --marker-at 40 --marker-size 4
python3 config/pose_probe.py yard     --out runs/yard-marker15 --marker-xy 15 0
python3 config/pose_timing.py runs/pose-timing
python3 config/analyze.py . && python3 config/analyze_extra.py .
```

每 run 独立 `GZ_PARTITION`；只起 `gz sim -r <静态世界>`，**不**起 ros2 launch、**不** spawn 车 /
目标、**不**起任务 / 跟踪 / 控制链。世界由 `_inject_static_obstacles` 生成（与核查器同一实现）。

## 结论

- **浅背景假阴性已消除**：两次独立 run 中 `probe_topdown` 的 `forced_topdown=true`，位姿回读
  `matched`、位置误差 0.000 m、姿态误差 0.000°，而同一帧 `skyband=0.1292`。`skyband` 的高值来自
  **200×200 m 地面在 z=118 处被画面截断**，几何预测 0.1301 与实测差 0.0009；同一 GUI 内高度扫描
  五点的预测/实测差 ≤0.0009。以实测焦距 414.876 px、视口高度 952 px 和地面半宽 100 m 代入预测式，
  旧阈值 0.05 的临界高度约 96.8 m。回读发生在取帧之前（两帧 mtime 落后探针起点 6.72 / 9.83 s）。
- **有效视场**：90° 配置实测 **90.086°**（质心法，20/20 板，RMS 0.148 px）、**90.093°/90.075°**（x/y 间距法）；
  60° 配置实测 **60.056°**（19/19 板，RMS 0.242 px）、**60.062°/60.049°**。质心法的两配置互差 **30.030°**。
- **视场定义 vs 地标识别**：把同一批圆柱地标从"按各自顶面高度"改成"全部按地面 z=0"，
  实测值从 90.692° 变到 89.544°（**1.148°** 的口径差），而两次 run 之间该值逐位相同（0.000°）。
  边缘尺寸法的离散度（f 标准差 11.5 px）比质心法（0.148 px RMS）大两个量级，说明剩余误差主要在
  **地标识别**（亚像素边缘、抗锯齿）。90° 配置引用标定板结果 90.086°。旧的 90.782° 保留为圆柱地标估计。
  标定板复算使用 `config/analyze_extra.py`，按各配置的名义视场分别设置关联初值。
- **相机请求与实体到达可分离**：空闲 75 s / yard 129 s 逐字节不变；单次相机请求稳定改变 **2859 px**
  （max 18，全画面孤立单像素）；单个 4 m 静态标记到达稳定改变 **1189 px**（max 83，聚集在
  33×34 px 一块）。两者重叠 **1 px**。早到（t=8.5 s）与晚到（t=41.9 s）标记的最终帧**逐字节相同**。
- **历史 yard 迟到像素的归因范围**：历史差异共 78 px，其中 54 px 与 `create` 对照逐像素重合。
  其余 24 px 的位置、颜色和出现时段与历史实体到达记录一致。新增普通静态标记的对照独立验证了
  局部像素变化的机制。现有像素分辨率不足以区分该历史实体的具体视觉部件。
- **未决**：探针 118 m 帧反解出的相机高度为 117.197 m（比回读 118 差 0.803 m，0.68%），
  与"band 亚像素边界 + 地面网格离散"的量级一致但未独立证实。

## 保留理由

满足收录标准：问题可复用（GUI 取证判据与视场标定口径，服务 ADR-0029/ADR-0021 的复核）；
被 accepted ADR 引用；可复现（`config/pose_probe.py` + `worldgen.json` 世界指纹 + 独立分区）；
结论带数字；有完整 run（`runs/` 17 个，`metrics/` 11 份结构化指标）。
