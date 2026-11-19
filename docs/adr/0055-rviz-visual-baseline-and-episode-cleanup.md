<a id="top"></a>
# 地面 RViz 视觉基线：六层分组、语义色板、删除 Odometry display 与 episode 边界清理

> **结论**：默认 preset 采用浅灰底（`#EEF1F4`）+ 六层分组（World / Map / Planning / Vehicles / Sensing / Evidence）；活动路径 `#005DB8`、线宽 0.18 且 `Pose Style: None`，历史轨迹由 `viz_markers::car_path` 单一 Marker 承担；`rviz_default_plugins/Odometry` 整条删除，Axes/TF/RobotModel 只允许在默认关闭的 debug 组；episode 清理唯一依据是 `/agc/task/episode`，静态层独立 latched 主题，晚订阅可重建。

## Status

accepted（2026-11-18）

## 背景

默认 preset 的深色底（`18, 20, 24`）与高饱和绿/黄/红让规划图、扫描点、车辆与历史轨迹争夺同一层注意力，灰度录屏下几乎不可分辨。`Odometry` display（`Keep: 200`）同时保留历史姿态并绘制方向指示，是车头箭头/残影的最可信来源；`car_path` 与它重复表达历史。

显示层不分层：地图、扫描、Marker、路径、里程计混在三个组里；证据图层与主图同组，打开证据需改动主图开关。`viz_markers` 的静态几何只在启动后发一次，且与动态层共用 depth 1 的发布器——晚加入的 RViz 只收到最后一条动态样本，静态背景丢失；目标消失、episode 复位后旧 marker 也不会被清。

## 决策

### (a) 视觉语言与语义色板

- 背景浅灰 `#EEF1F4`（近白、低饱和）。数值是**审图起点**，不是已标定参数。
- 语义色板（Marker 色值只在 `viz_markers.py` 常量里；RViz 原生图层颜色只在 `.rviz`，两处不复制）：

| 语义 | 值 | 第二通道（灰度可辨） |
|---|---|---|
| 活动路径 | `#005DB8` | 线宽 0.18、连续、全不透明 |
| 历史轨迹 | `#647784` | 线宽 0.08、alpha 0.12→0.90 且明度反向渐变 |
| 地面车 | `#006F68` | Husky 底盘轮廓 |
| 己方 UAV | `#51478E` | x500 轮廓 |
| 目标 UAV | `#AA3746` | 同款机身但显示尺度 4.7 vs 4.0（1.18×） |
| 扫描点 | `#9A5BC4` | alpha 0.30、点尺寸 0.04 |
| 静态几何 | `#6B7887` | alpha 0.30、默认关 |
| 作业区边界 | `#3E4650` | alpha 0.65 |

- 类别判定**不只依赖颜色**：线宽、明度/透明度、mesh 轮廓与尺寸共同承担；方向只由真实 mesh pose / TF 表达，不添加箭头。

### (b) 显示分组与默认开关

六组固定顺序：`World / Frame`（Grid 低对比、默认关；Axes 不在此组）、`Map / Risk`（`/agc/map`，`Draw Behind: true`，Alpha **0.72**，加**默认开启**的半透明障碍物 `/agc/viz/markers/static`）、`Planning`（`/agc/ground/path`）、`Vehicles`（`/agc/viz/markers`）、`Sensing`（`/agc/ground/scan`）、`Evidence / Debug`（组级默认关：`/agc/map/evidence`、Axes）。

- Fixed Frame 固定 `map`；保存三个固定视角（正俯视、斜视 3/4、近景跟随车）。
- `/agc/map` 的 Alpha 取 **0.72**（取代 [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top) 记录的 0.85）：浅灰底上 0.85 会压住路径层级，0.72 仍保证风险可读且证据层更淡（0.25）。地图仍只显示真实栅格语义，不为配色新增数据链。

### (c) 视觉事实的唯一来源

- **`Odometry` display 整体删除**（不是改 `Keep`）。`/agc/ground/odom` 话题保留（位姿输入），历史轨迹只由 `car_path` 一个 Marker 表达；任何 `Pose`/TF 箭头 display 不得进入默认 preset。
- 路径 display：`Line Style: Lines`、`Pose Style: None`、线宽 0.18；不启用 pose 箭头。
- 三机各**一个模型 marker**，`_body_markers` 只返回模型本体，不生成 Arrow/文字 marker。
- **障碍物显示**：世界几何以半透明 Marker（`STATIC_RGB`、alpha **0.45**）在 `Map / Risk` 组默认显示，Displays 面板该条目的勾选就是开关；关闭它不改变规划/安全（可视化只读）。几何仍来自与 `/agc/map` 相同的世界清单，不新增第二真源；`/agc/map` 栅格继续承担风险/未知语义。

### (d) episode 清理与晚订阅重建

- `viz_markers` 订阅 `/agc/task/episode`（`Int32`，transient_local；仅 start/reset 成功后递增，与 [ADR-0016](0016-episode-window-and-sample-validity.md#top) 身份口径一致）。值变化即清空 `car_path`，并入队显式 `DELETE` 旧 `(car_path, 1)` 与旧 `target_*_body` —— RViz 不会因新 MarkerArray 缺项而清旧点。
- **不用**"收到一条 odom"，**不用**时间倒退作唯一依据：暂停、跳时、晚订阅都会误判。
- 静态几何改由**独立 latched 发布器** `/agc/viz/markers/static` 发布，动态流不再混静态 marker，晚启动的 RViz 能重建背景。
- 空 `/agc/targets` 表示本拍无新观测（[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)），保持上一帧；真实消失的目标显式 DELETE。
- 可视化只读：清轨迹/删 marker 均走可视化输出，绝不向控制或规划话题发假的空路径/空速度。

### (e) 验证

- 离线契约（`scripts/checks/self/test_rviz_config_contract.py`、`test_viz_markers_style.py`）：六组与默认开关、Odometry 不存在、Axes 默认关、路径色 `0;93;184`、线宽/`Pose Style: None`、色板常量唯一、episode 清理与 `Marker.DELETE`、静态层独立 latched 发布器、旧高饱和配色不得回流。
- 插件类存在性：`.rviz` 的 `Class` 用插件 `name` 比对（不是 C++ `type`），当前 display 类均在已安装 `rviz_default_plugins` 中。
- 已做：`rviz2 -d <config>` 在真实显示上启动无 error/not found（配置可被 RViz 接受）。
- **已取证（Gazebo GUI 相机取帧）**：`yard` 与 `dense_map` 各一张正俯视截图 + 一段 20 帧序列（1 s 间隔），落在 `experiments/demo/gui-evidence-20261119/`。取帧走 `scripts/demo/gui_capture.py`（Gazebo `Screenshot` 插件从 3D 视图相机直接取帧，不经窗口合成器）。
  - **但这批截图不足以验收，且有一处未定位异常**：两次 run 的 `world_map` 分别确为 `yard` 与 `dense_map`（`scene_manifest.json` 与 launch 日志均如此），而两张截图的**静态区域完全相同**——848/791112 像素差异（0.1%）、散布全图，中心区 `mean/std/min/max` 逐项相等。`dense_map` 的 486 个障碍（高 0.6–3.0 m）在 118 m 正俯视下本应清晰可见。**该现象原因未定位**，因此这两张图**不能**用来证明任一地图的视觉基线。
- **尚未做**：三视角与 30 s 转弯残影的灰度审图、reset 后跨 episode 画面的 GUI 取证。在补做且上述异常定位之前，**不得宣称"视觉验收通过"**。

## 不做什么 / 被否方案

- **保留 Odometry display 但把 Keep 改成 1** —— 否因：仍会绘制方向指示与历史姿态，且与 `car_path` 重复表达历史。
- **用"收到 odom"/时间倒退判断新 episode** —— 否因：暂停、跳时、晚订阅都会误判；`/agc/task/episode` 是唯一成功事务事实。
- **把 Marker 色值写进 `.rviz` 或在两处各写一份** —— 否因：两处必然漂移；Marker 与原生图层各自单一维护点。
- **为配色新增地图数据链 / 第二真源** —— 否因：显示层不得改变数据语义与决策前提。
- **复制外部项目的 ROS1 rviz 配置** —— 否因：只吸收分组与视觉语言，接口/字段按本仓冻结。

## Consequences

- **正面**：默认视图有稳定层级与语义色板；车头箭头与历史姿态残影来源被物理删除；晚订阅与 episode 切换不再留幽灵轨迹；灰度录屏仍可区分类别。
- **代价 / 限制**：`/agc/map` 可见度从 0.85 降到 0.72（浅底权衡）；障碍物为显示层叠加，其形状取自世界几何、不是规划/安全真源；`car_path` 上限仍为 500 点（当前发布频率下约数十秒），更长历史需另立窗口语义；C4 场景级 GUI 取证尚未完成。
- **验证**：见 (e)；契约测试随本决策更新，新增"旧配色不得回流"的反向断言。

## 代码位置

- `src/agc_task/config/agc_demo.rviz`：六组、色板、`Alpha 0.72`、`Odometry` 删除、三视角。
- `src/agc_task/scripts/viz_markers.py`：`CAR_RGB` 等单一色板、`on_episode`/`_delete_marker`、静态层独立发布器、空目标保持上一帧。
- `scripts/checks/self/test_rviz_config_contract.py`、`scripts/checks/self/test_viz_markers_style.py`：离线契约。
- [ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)：`/agc/map` Alpha 的现行值已由本决策更新。

## 参考

- 地图真源与未知策略：[ADR-0035](0035-perception-map-representation-and-unknown-policy.md#top)；episode 身份：[ADR-0016](0016-episode-window-and-sample-validity.md#top)；感知口径（空观测不是消失）：[ADR-0009](0009-perception-truth-derived-and-vision-path.md#top)；指标与录制边界：[ADR-0018](0018-acceptance-and-coverage-matrix.md#top)。