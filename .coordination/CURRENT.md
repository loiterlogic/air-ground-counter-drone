<a id="current"></a>
# 当前交接

> 本表由 **Leader 独占写入**（[写入归属](README.md#files)）；Worker 不改本文件任何字段。
> 状态口径见[状态机与流转](README.md#states)：`空闲` 时**不接单**。

- 状态：**空闲**（无在办任务）
- 任务 ID：**无** · 轮次：**无**
- 最近更新：2026-11-17（Leader）

## 最近结档

| 任务 | 结档日 | 结论归宿 |
|---|---|---|
| `20261104-002-target-motion-speed` 目标运动规则与三主体速度体制 | 2026-11-17（第 4 轮补验收） | [ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#rework)（含 P1/P2/P3 逐项验收与 **P3 未达标**的如实登记） |
| `20261104-001-nadir-camera` 机载正下视相机 | 2026-11-04 | [ADR-0030](../docs/adr/0030-nadir-camera-capability.md#top)、[飞行高度分层](../docs/conventions/飞行高度分层与按地图定高.md#camera-split) |
| `20261102-002-n1-vision-minimal-loop` 视觉最小闭环 | **不结档，已被退役取代** | 视觉定位路径于 2026-11-04 整体退役（[ADR-0009](../docs/adr/0009-perception-truth-derived-and-vision-path.md#top)）；N1 的缺口随之失效，逐轮台账已于 2026-11-17 删除 |
| `20261102-001-h0-altitude-semantics` 高度语义 | 2026-11-02 | ADR-0014 / ADR-0007 |

## 交接说明

- **三条链均已收口**：A（相机）、B（运动规则与速度体制）验收归档；N1（视觉最小闭环）被**退役**取代，不是"完成"也不是"待办"。
- **B 链的 P3 是已知未完成项**，不得读成已达标：`prove_pure_addition.py` 的前提（改动未入库）已消失，当前退出码 1；ADR-0031「返工记录」写明替代证据与"重写为 commit 级断言"的后续项。
- **`task/` 目录已清空**（三个链的逐轮台账按[台账归档](README.md#files)删除，结论已并入 ADR 与本节）。
- 视觉路径相关的一切（`perception_path` / `vision_detector` / `camera_tf` / `vision_target`）**不存在**；产物 schema 里残留的三个键是 ABI 不漂移，不是可选路径。

## 编排史

`sim.lock` / `docs.lock` 的并行与串行规则、`/dev/shm` 判据修正、STOP-20261104 的根因与重启记录，均属**已结档的过程事实**，原样保留在 [STOP-20261104.md](STOP-20261104.md#stop) 与 [协作规则](README.md#protocol)，本节不复述。
