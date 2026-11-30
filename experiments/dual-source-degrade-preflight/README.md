<a id="top"></a>
# dual-source-degrade-preflight

## 问题

双源地面障碍感知链能否在真实 Gazebo GUI 的 `yard` 场景中稳定进入 `FULL` 并起步，在相机断流时切到 `LIDAR_ONLY` 限速行驶，并在相机恢复后回到 `FULL`？[ADR-0064](../../docs/adr/0064-dual-source-ground-obstacle-perception.md#top)

## 结论

- **未通过（blocked）**：四轮 GUI 复跑里 `/agc/map/source_status` 的 `FULL` 只出现 **0–1 拍**（`LIDAR_ONLY` 291–305 拍、`CAM_ONLY` 恒为 0），车位移 **0.0 m**、`/agc/ground/cmd_vel` 最大 **0.0 m/s**，四轮均为 `MISSION_FAILED / TIMEOUT`。任务单的「正常起步 → 仅切相机 → 相机恢复」**一步都未进入**。
- 首个阻塞在**相机源新鲜度与 `FULL` 门控**：`cam_age_s` 中位 0.82–0.84 s、p95 0.98–0.99 s、最大 1.000 s，紧贴 `source_max_age_s=1.0`；`cam_valid` 仅在 2 Hz 发布点的 51–74% 成立，使 `cam_contiguous_s_` 的 1.0 s 迟滞持续被重置。根因侧写是 `nadir_projection` 单帧 207–362 ms（p95 最高 1183 ms）、实测帧率 2.75–4.59 Hz，而预算 100 ms。
- 已证实的**前置环节**：世界/实体/PX4 就绪、`GROUND_APPROACH` 进入、目标可见率 0.997–0.998、激光源 `lidar_valid_ratio=1.0`、`/agc/map/valid` 100% 为真、各诊断话题均正常发布。
- 下游如实降级：安全层全窗 `cam_degraded=true`，先 `unknown ratio=1.000`、后固定 `swept hit@(68,101) d_iso=0.000`；规划器同期以 `start_not_free` / `start_evidence_missing`（`start_snapshot_wait_ms` 走满 0.6 s）拒绝。
- 排除项：首轮 4.4 GB bag 录制不是原因——去 bag 连跑三轮，`FULL` 仍 0–1、位移仍 0。
- **碰撞真值缺测**：`/agc/ground/contact` 四轮 0 条消息，`collision_count=null`；不声称「原始碰撞 = 0」。

## 运行

```bash
cd /home/chen/AGC
./run_demo.sh --gui --backend full --scene custom --map yard --entities all \
    --target-motion static --planner hybrid_astar --trajectory-tracker onboard --duration 180
# 同 DDS 环境另开终端：
python3 experiments/dual-source-degrade-preflight/<run>/config/preflight_probe.py \
    --out /tmp/probe --hold-s 8
```

reuse 口径：seed 0、`custom`/`yard`、`safety_enforce=true`、基线 `37c38289`（双源实现 `4d17bc5`）。生效参数各 run `config/*.applied.yaml`。

| run_id | summary run_id | `FULL`/`LIDAR_ONLY`/`INVALID` | 位移 | 起步失败归因 |
|---|---|---|---|---|
| `20261128-yard-0-110233-657b` | `20261128-custom-0-110357-9032` | 0 / 293 / 13 | 0.0 m | `start_evidence_missing` 61、`start_not_free` 15、`goal_not_free` 1 |
| `20261128-yard-0-111910-16af` | `20261128-custom-0-111916-5909` | 1 / 291 / 12 | 0.0 m | `start_not_free` 29 |
| `20261128-yard-0-112607-308c` | `20261128-custom-0-112612-4637` | 0 / 305 / 12 | 0.0 m | `start_not_free` 29 |
| `20261128-yard-0-112944-7159` | `20261128-custom-0-112958-1191` | 0 / 300 / 12 | 0.0 m | `start_collision` 9、`start_evidence_missing` 12、`start_not_free` 19 |

## 保留理由

四轮 GUI 运行保留原始采样、bag、图像和版本指纹，可复核相机产出率和 `FULL` 门控的关系。[ADR-0064](../../docs/adr/0064-dual-source-ground-obstacle-perception.md#top)
