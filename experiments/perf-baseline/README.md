# AGC P0-1 重构前性能基线快照（Pre-Phase 1）

> 对应路线图 [`docs/plan/architecture-optimization.md`](../../docs/plan/architecture-optimization.md) `#0-1`，固化于 Phase 1 改造之前，作为 Phase 2 传感器降载、安全层空间索引与通信优化的客观前后对比分母。

## 采集口径

- **快照目录**：`experiments/perf-baseline/pre-phase1-20261129/`（`baseline.json`、`summary.md`）
- **采集时间**：`2026-11-29T17:48:53+0800`
- **基线提交**：`37c3828987`（分支 `main`，含 Phase 0 收尾补强）
- **宿主机**：`chen-Legion-R9000P-ARX8`（Linux `7.0.0-43-generic`，RTX 4060 Laptop GPU 8188 MiB，GLX+EGL direct rendering，`lo` 无组播 → DDS `subnet-shm`）
- **采集命令**：
  ```bash
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 scripts/tools/perf_baseline.py \
    --scenarios s08,dense_map --modes headless \
    --ablations all_sensors,no_lidar --sample-s 25 \
    --warmup-timeout-s 200 --perf-profile-s 15 \
    --out-dir experiments/perf-baseline/pre-phase1-20261129
  ```
- **消融口径说明**：`no_lidar` 通过 `--no-car-lidar`（`car_enable_lidar:=false`）仅关闭 `agc_car` 的 Gazebo `gpu_lidar` 插件，完整保留地面车物理、规划器、`ground_safety_filter` 与 RL 节点（不再混杂 `--entities air`）。

## 汇总数据（Headless）

| 场景 | 消融 | RTF 均值 | 总 CPU% | 总 RSS (MB) | DDS 总吞吐 (MB/s) | Camera / Footprint / LiDAR / Grid (MB/s) | Safety `budget_ms` P50/P95/P99 (ms) | Nadir `frame_wall_ms` P50/P95/P99 (ms) | Nadir 均值足迹点 |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|
| `s08` (`custom`/`yard`) | `all_sensors` | 0.918 | 347.7 | 4528 | 215.92 | 88.57 / 116.24 / 4.70 / 6.42 | 0.01 / 0.06 / 0.10 (`n=500`) | 117.90 / 139.66 / 144.24 (`n=63`) | 346,484 |
| `s08` (`custom`/`yard`) | `no_lidar` | 0.958 | 447.0 | 4634 | 211.76 | 88.83 / 116.75 / **0.00** / 6.19 | 0.02 / 0.06 / 0.09 (`n=492`) | 133.63 / 147.69 / 149.82 (`n=107`) | 355,257 |
| `dense_map` (`dense_scene`) | `all_sensors` | 1.001 | 532.4 | 5784 | 226.91 | 87.25 / 128.33 / 4.78 / 6.56 | 0.03 / 0.55 / 0.90 (`n=498`) | 132.84 / 147.15 / 151.19 (`n=118`) | 363,534 |
| `dense_map` (`dense_scene`) | `no_lidar` | 0.984 | 495.0 | 5736 | 225.26 | 87.57 / 131.53 / **0.00** / 6.17 | 0.02 / 0.08 / 0.10 (`n=498`) | 129.27 / 143.65 / 150.83 (`n=115`) | 362,823 |

## 关键瓶颈结论（指导 Phase 2 优先级）

1. **第一瓶颈是下视感知管线（`1152²` 深度/分割图 + `nadir_projection` + `/agc/obstacle_footprints`）**：
   - `nadir_projection` 单帧墙钟耗时持续超 `100 ms` 预算（`dense_map` 下 **P50 = 132.8 ms、P95 = 147.1 ms、P99 = 151.2 ms**），单帧产出约 **35–36 万**足迹点；
   - `camera`（`~88 MB/s`）与 `footprint`（`~116–131 MB/s`）合计占满整栈 DDS 带宽的 **95%**（`204–219 MB/s / 226.9 MB/s`），也直接印证了 `#0-3` 把 `/agc/obstacle_footprints` 移出默认黑盒录包的必要性。
2. **安全层 `ground_safety_filter` 在当前采样窗口下 P99 ≤ 0.90 ms（`budget_exceeded_count=0`）**：
   - 干净关闭 LiDAR 后，`dense_map` 下安全层 P99 从 `0.90 ms` 降至 `0.10 ms`，确认 LiDAR 点云扫掠占其绝大部分耗时（满载接近高密障碍扫掠峰值时仍需 `#2-1` 体素/扇区化兜底）。
3. **函数级 `perf` 火焰图状态**：
   - 本机内核 `/proc/sys/kernel/perf_event_paranoid = 4`，非特权采样被内核拒绝，脚本已如实记录 `blocked_by_perf_event_paranoid`；若需在宿主机产出 `gz_server` 与 `ground_safety_filter` 的 15 s 折叠栈与热点报告，可先由宿主机管理员执行 `sudo sysctl -w kernel.perf_event_paranoid=1` 后重跑上述命令（脚本已内置 `perf record/report/script` 自动折叠与 Top 函数入库）。
