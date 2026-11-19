<a id="goal"></a>
## 目标

补齐三处**取证类**欠账。它们不阻塞主线，但都写明了"未做前不得宣称对应能力已验收"。

<a id="items"></a>
## 三项

| 出处 | 欠账 | 现状态 |
|---|---|---|
| [ADR-0055](../adr/0055-rviz-visual-baseline-and-episode-cleanup.md#top) | `yard` / `dense_map` 截图、三视角、30 s 残影、reset 后跨 episode 的 GUI 取证 | 尚未做；补做前**不得宣称视觉验收通过** |
| [ADR-0045](../adr/0045-ground-safety-layer-self-owned.md#top) | "最小障碍场景"快速回归 | 缺失；须新建场景并按场景轴登记 |
| [ADR-0031](../adr/0031-target-motion-and-speed-regime.md#known-gaps) | `irregular` 机体峰值 `1.18` 是**外推非实测** | s18 / s19 授权射击前必须重标 |

<a id="scope"></a>
## 实施边界

- **不**改视觉基线本身的色板与图层决策（ADR-0055 已定）。
- 新建场景只登记"最小障碍场景"这一格，不顺手扩场景轴其它格。
- 不因取证通过就宣称安全层达标——取证只回答"看到的是否与文档一致"。

<a id="steps"></a>
## 步骤

1. ADR-0055 取证：按已定的六层分组与语义色板，在 `yard` 与 `dense_map` 各出截图；补三视角、30 s 残影、reset 后跨 episode 三组证据；落 `experiments/`。
2. ADR-0045 最小障碍场景：先过几何可行性闸门（障碍顶面高度、相机高度、像素尺寸、goal 在障碍另一侧、逼近段长度），再登记场景；判据只读 `/agc/ground/safety_status` 的 `state`，禁止从"速度变小"反推介入。
3. ADR-0031 `irregular` 峰值重标：实测机体峰值速度，替换外推值 `1.18`，回写 ADR 的已知缺口条目。

<a id="exit"></a>
## 出口判据

- ADR-0055：四类取证各有产物且落在 `experiments/`，`check_experiments_layout.py --static` 绿。
- ADR-0045：最小障碍场景已登记，且有一个 run 能证明三档介入被判据识别（不是靠速度反推）。
- ADR-0031：`irregular` 峰值改为实测值并标注口径；ADR 已知缺口条目相应更新。

<a id="deps"></a>
## 依赖与并行

- **前置**：`ground-chain-intake`（在制品入库）。
- **独占**：取证需 GUI / 仿真，与整链实测链争资源——二者不得同时跑。
- **并行**：第 3 项（峰值重标）是纯数值测量，可与前两项错开执行。

<a id="risks"></a>
## 风险

- 最小障碍场景可能再次撞上"当前口径下几何上无法产出障碍"（ADR-0045 已记录过一次根因：相机视野与单平面激光差异）。若闸门不过，按失败登记并请用户裁定是否调整场景而非判据。
