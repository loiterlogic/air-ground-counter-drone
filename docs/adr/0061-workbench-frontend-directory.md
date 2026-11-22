<a id="top"></a>
# 工作台前端目录

> **结论**：仓库根目录的 `workbench_ui/` 存放本地仿真工作台的前端源码与网页开发规范，`scripts/demo/workbench.py` 负责提供页面并复用现有演示入口。

## Status

accepted（2026-11-21，用户裁定）

## 背景

前端页面、样式与交互代码需要独立维护。网页开发规范与前端源码放在同一目录，方便开发时查找。

## 决策

- `workbench_ui/` 属于公开源码与文档范围。运行归档沿用 [ADR-0025](0025-publishing-boundary-and-retirement.md#top) 的入库边界。
- 工作台服务按仓库根定位前端目录，并通过现有固定 URL 提供 HTML、CSS 与 JavaScript。启动命令和仿真编排继续由演示脚本承担。
- 网页开发规范位于 `workbench_ui/网页开发规范.md`，记录主题和系统说明页的开发约定。
- 系统说明页按目录展示 `docs/manuals/` 的 Markdown，目录与运行配置设计遵循 [ADR-0062](0062-workbench-run-configuration.md#top)。

## 验证

启动本地工作台，访问 `/`、`/manuals` 与 `/api/options`，核对静态资源位置和 Markdown 渲染来源。

## 代码位置

- 前端入口：[index.html](../../workbench_ui/index.html)
- 静态资源定位：[workbench.py](../../scripts/demo/workbench.py) 的 `ASSETS`
- 本地规范：[网页开发规范](../../workbench_ui/网页开发规范.md#palette)
