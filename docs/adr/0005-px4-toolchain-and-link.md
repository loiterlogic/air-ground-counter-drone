<a id="top"></a>
# PX4 工具链：uXRCE-DDS 链路、本体依赖与 pin 清单

> **结论**：空中链路用 Micro-XRCE-DDS Agent + `px4_msgs` 直连 uORB（弃 MAVROS）；PX4 本体作 `toolchain/` 外部依赖并 pin 到 v1.15.4、`px4_msgs` 内联入库；pin / 根 / 第三方资产各有只读校验脚本，缺失即 FAIL。

## Status

accepted（2026-11-02）

## 背景

空中链路必须先定协议与本体形态，否则节点无法处理 uORB 语义，工作空间也界定不了「什么进 colcon、什么进 git」。`toolchain/` 内容不入 git（仅放行 README），一旦 pin 只记 tag，新机器可能拿不到兼容输入或产出不同 DDS / PX4 行为——而「已有机器构建成功」不等于可从空目录重建。第三方 mesh 的来源与许可若只有注释断言，交付时说不清哪些资产原创、来源与许可如何。

## 决策

### (a) 链路协议：uXRCE-DDS + `px4_msgs`

空中链路以 Micro-XRCE-DDS Agent + `px4_msgs`（`release/1.15`，与固件 v1.15.4 同版）直连 PX4 uORB，**弃用 MAVROS / MAVLink 中间层**。节点自行处理 uORB 语义：微秒时间戳、NED/FRD 与 ENU 的换算、QoS 配置。`px4_ros_com` 仅作示例参考。

### (b) 本体形态：`toolchain/` 外部依赖 + `px4_msgs` 内联

- **PX4 本体（固件 / SITL）**：作 `toolchain/` 外部依赖，**不入 colcon、不入 git**（`toolchain/COLCON_IGNORE` + `.gitignore` 仅放行 `/toolchain/README.md`），以 **v1.15.4 + 子模块 SHA** pin 住。
- **`px4_msgs` 内联入库**于 `src/`：接口包必须在工作空间内编译才能被 `ros2 interface show` 与其它包依赖发现（对照：外部运行时栈走 apt + `<depend>`；包边界见 [ADR-0020](0020-package-boundaries-and-runtime-topology.md#top)）。
- **版本同步**：PX4 版本与 `px4_msgs` 必须同步（v1.15.4 对 `release/1.15`），升级须连同本篇复核。
- **agent 现行版本 v2.4.3**（对系统 Fast DDS 2.14 / fastcdr 2.2 构建，与 ROS 2 Jazzy 同源）。版本不兼容的 agent（自建 DDS 2.11）不得使用。

### (c) `toolchain/README.md` = 唯一入库的可重建 pin 清单

`toolchain/` 其余内容被忽略，pin 值**只能**写在该 README 内（写到别处即随忽略丢失）。除人读摘要表外，含 fenced YAML 机器可读块（`agc_toolchain_pins:`，`schema: 1`）：

| 键 | 内容 |
|---|---|
| `git_repos` | PX4（`tag` `v1.15.4` + `head` + **9 个 SITL(gz) 必需子模块逐条 SHA**）、uXRCE-DDS-Agent（`tag` `v2.4.3` + `head`） |
| `artifacts` | 宿主包装脚本、Agent 和 PX4 SITL 预编二进制的 `sha256` |
| `local_patches` / `source_artifacts` | 构建前校验的 PX4 补丁与 [自研兼容头](../toolchain/fmt_compat.hpp) |
| `build_options` | PX4 `config=px4_sitl_default` + `config_file=boards/px4/sitl/default.px4board` + `RelWithDebInfo`；Agent `build_ros` + 系统 FastDDS / FastCDR / Logger、`Release`、`-include` 兼容头 |
| `dds_versions` | ROS 侧 `fastrtps` / `fastcdr`；host `spdlog` / `fmt`；`localdeps/sysroot` 的 `spdlog` / `fmt` |
| `localdeps_debs` | `localdeps/debs/` 逐包 `sha256`（离线 `.deb` 的来源与哈希） |

README 另含「从空目录恢复（配方）」节（克隆 tag + 初始化 9 子模块 → PX4 SITL 构建 → agent 构建 → 入口包装脚本 → 离线 `.deb` → 运行期环境 `PX4_GZ_STANDALONE` / `PX4_GZ_WORLD=agc_world` / `PX4_SIM_MODEL=gz_x500` / `GZ_SIM_RESOURCE_PATH` → 校验脚本）与「离线包访问方式」节（GitHub 极慢走 Gitee 镜像；pip 走清华源；`localdeps/debs` 为 Ubuntu 24.04 noble amd64 离线包；ROS 侧 DDS 直接来自 `/opt/ros/jazzy`，无需自建）。

### (d) 一致性校验：`scripts/tools/toolchain_pin_check.py`

只读脚本，解析上述 yaml 块并**逐项比对实测**：产物 `sha256`、仓库 `HEAD` / `tag`、子模块 SHA（区分 `missing` / `not_initialized`）、依赖版本（`dpkg-query` + sysroot 头文件宏）、离线包哈希**集合**双向差集。**缺失即 FAIL**（不静默忽略）；`dpkg-query` 不可用记 **SKIP** 而非 PASS；`ok=false` 即退出码 1。任何不一致必须显式报出，不得以「环境差异」放行。

### (e) 工具链根显式注入与启动前校验

- 两入口通过 `agc_root:=<path>`、`AGC_ROOT`、当前工作目录依次解析工具链根。ROS 安装资源经 ament index 解析。两入口与 `scripts/tools/toolchain_root_check.py` 复用同一可执行路径校验。环境变量 `AGC_XRCE_AGENT` 可替换 Agent 入口，方便直接加载已锁定的二进制。
- PX4 启动配置和 `parameters*.bson` 按运行目录和实例复制。由调用者指定 `px4_run_root` 留存运行证据，留空时创建独立临时目录。共享 PX4 构建树仅供读取。完整入口在参数注入成功后才放行 SITL 就绪门。
- Worker 镜像在固定摘要的 Jazzy/Harmonic 基础镜像中编译工作空间，可使用内置工具链或显式只读挂载宿主工具链；两种路径都保留每实例独立运行目录。部署用法见 [Worker 容器](../../docker/README.md)。

### (f) 第三方资产来源、许可与哈希清单

- `docs/conventions/第三方资产与许可.md` = 政策 + 人读表 + fenced YAML 块（`agc_third_party_assets:`，`schema: 1`），逐资产记 **id / 上游来源（模型名 / owner / 资源 id / 取得方式）/ 下载版本 / 上游许可 / 署名 / `sha256`**。
- **许可分列、不外推**：自有包（`agc_*`）的 `Proprietary` **仅**适用自有代码，**不得**外推给第三方资产；第三方逐资产独立登记且**不得**标 `Proprietary`；不改包版本号。
- **据实登记、未核实即未决**：许可无法当场核实时登记候选许可 + `license_status: unresolved` + 理由（`license_note`），**禁止**未经验证地断言。
- **署名随资产入库**：`src/agc_sim/models/agc_car/meshes/NOTICE` 承载来源 / 署名 / 许可状态（含显式未决）；`agc_car.sdf.xacro` 顶部注释**引用**清单而非断言许可。
- `scripts/tools/third_party_asset_check.py`（只读、退出码语义）：清单与实测 `sha256` 一致、无未列出 mesh（双向集合）、第三方未标 `Proprietary`、`unresolved` 须有理由。

<a id="clean-rebuild"></a>
### (g) 干净环境重建的独立证据

容器构建从 pin 清单取源码，先跑 `--mode source`，再编译 PX4 与 Agent；自研兼容头和补丁随 Git 提供，最终镜像只带运行产物和本次编译的 `build-manifest.json`，不比对另一环境的预编二进制哈希。空目录 Docker 构建、镜像体积和整链终态仍待实测；源码校验和宿主机已有产物不能替代该证据。

## 不做什么

- **MAVROS(2) 桥接** —— 被否：多一层序列化、延迟更高，且非 PX4 + ROS 2 官方主推方向。
- **PX4 源码 vendor 进 `src/`** —— 被否：体积大、非 ROS 包、构建重，污染 colcon 工作空间。
- **系统级 apt PX4** —— 被否：无合适发行包，且需自定义 SITL 机型 / 世界。
- **pin 清单拆成独立入库文件（JSON / 单独 md）** —— 被否：`toolchain/` 内容被忽略，独立文件不入库即丢失。
- **`parents[N]` 上溯推断根 / 只硬编码绝对路径** —— 被否：前者依赖 install 布局且无存在性校验，后者不可覆盖、不便测试。
- **沿用注释里的许可断言 / 把 `Proprietary` 覆盖所有资产** —— 被否：未核实且与上游口径不一致；错置第三方许可、违署名要求。
- 不回退 agent 2.4.2；不「只记 tag、不记 HEAD / submodule / 产物哈希」；不复制现有 `build/` 当重建证明；不改冻结消息 ABI 与参数单一注入语义。

## Consequences

- **正面**：链路协议与本体形态唯一；任一 pin 漂移可当场报出；根来源唯一显式、缺失即拒启动；资产来源 / 许可 / 哈希独立可核。
- **代价 / 限制**：工具链产物随构建输入变化，重新构建后须核对产物与 pin 清单。运行镜像的 Mesa 用户态与平台 GPU 设备、驱动属于不同的复现输入。
- **验证**：`python3 scripts/tools/toolchain_pin_check.py`、`python3 scripts/tools/toolchain_root_check.py`、`python3 scripts/tools/third_party_asset_check.py`，三者 `ok=false` 即退出码 1；pin 核对已进默认冒烟 `toolchain` 组。
- **未决**：干净环境端到端重建（冻结前）；Fuel 资源材料取回后置 `license_status: resolved`；多机 / CI 的工具链校验接入属后续。

## 代码位置

- pin 清单：`toolchain/README.md`
- 校验：`scripts/tools/toolchain_pin_check.py`、`scripts/tools/toolchain_root_check.py`、`scripts/tools/third_party_asset_check.py`
- 第三方资产政策与清单：`docs/conventions/第三方资产与许可.md`、`src/agc_sim/models/agc_car/meshes/NOTICE`

## 参考

- 文档真源分层与引用纪律：[ADR-0002](0002-docs-source-of-truth-and-reference-discipline.md#top)
- 包边界与运行拓扑：[ADR-0020](0020-package-boundaries-and-runtime-topology.md#top)
- uXRCE 启动可复现性：[ADR-0027](0027-uxrce-startup-reproducibility.md#top)
