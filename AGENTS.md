# AGC Project AGENTS.md

> 项目根 `/home/chen/AGC`（ROS2 Jazzy 空地协同无人机跟踪仿真）。**默认 Code-first**：先用 CodeGraph（[codegraph](.agents/skills/codegraph/SKILL.md)，无 MCP 时跑 `codegraph explore`）或源码定位，不预读全部文档；碰硬约束或跨包接口再按需查 [ADR 索引](docs/adr/README.md#adr-index) 或 [conventions/](docs/conventions/)。

## 高频本地命令（迭代用精准过滤，交卷跑整包/冒烟）

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
colcon build --packages-select <pkg> --symlink-install 2>&1 | tail -n 50
colcon test --packages-select <pkg> --ctest-args -R <case> --event-handlers console_direct+ 2>&1 | tail -n 50
pytest -q <test_file> -k <case> 2>&1 | tail -n 40        # 交卷前跑整包 colcon test / ./run_demo.sh test
./run_demo.sh test --only offline
```

## 变更分流（按体量选档，不拿重炮打蚊子）

- **Fast Lane（小修 / 单包 bug / 参数微调）**：**最小 diff、严禁顺带重构**；定位源码 → 补/改精准单测 → 跑单包 `colcon test` → 结束；不写 plan、不改 ADR、不派 dsh 试错调 bug（收尾的执行类全量回归/取证可按需委派）。
- **Standard Lane（跨包功能 / 接口或架构变更）**：简短 plan（≤80 行，结档即删）→ 纯核 + 单测 → 仅更新受影响的 1 篇 ADR 现行结论 → 全量回归与集成验收（整套回归/整链验收可派 dsh）。
- **Research Lane（科研实验 / 论文取数）**：冻结配置与判据 → dsh 执行并落 `experiments/<campaign>/README.md` → 一次性实验校验脚本不沉淀进 `scripts/checks/`。

## 硬护栏与完成标准（DoD）

- **不可变红线**：世界基准 `agc_world`（ENU）、机体系 `drone/base_link` / `car/base_link`（禁裸 `base_link`）、地面唯一执行口 `/agc/ground/cmd_vel`，完整清单见 [ADR-0020](docs/adr/0020-package-boundaries-and-runtime-topology.md#hard-constraints)；发现任一违反立即停止并报告。
- **DoD-1 可复现**：算法/逻辑缺陷须伴随本地单测或离线回放从红变绿（确属外部仿真环境问题除外）。
- **DoD-2 不破红线**：不违反 ADR-0020，受影响包的单测全绿。
- **DoD-3 干净交付**：本轮完结的临时脚本、已结档 plan、已收口的 `.handoff/tasks/<name>` 及废弃开关已随手删除。
- **DoD-4 证据诚实**：没跑的明说没跑，`TIMEOUT` 即失败，不靠推测宣称通过。

## 上下文效率与防空转（详见 [token-hygiene](.agents/skills/token-hygiene/SKILL.md)）

- 读代码先用 CodeGraph / `grep` 定位，**>400 行文件只按区间读**；跨文件大改或合入 `main` 后顺手跑 `codegraph sync`（零 token 保索引新鲜）。
- 编译/测试/日志命令在末尾管道截断（如 `| tail -n 50`），宽范围探索下放子代理只取结论。
- **两败即换视角**：同一报错/假设连续改 2 次未收敛，立即停手回退试探改动，重读原始输入/日志或换根因假设，禁止盲猜刷烂上下文。

## 抗熵与防腐蚀规则（禁建新形式警察脚本）

1. **先代码、再单测、最后文字**：重复踩坑按 `类型/API 封死 > 1 条包内单测 > 改 1 句规则` 处理；文档只记代码/YAML 看不出的「为什么」与边界，更新直接改写现状并删旧细节。
2. **纯核 + 触大即抽**：新算法/状态机默认写成零 ROS/Gazebo 依赖纯模块；**仅 Standard Lane** 新增状态/分支且触及 >600 行文件时顺手抽离子逻辑并补单测（Fast Lane 不顺带重构）。
3. **规则防腐蚀**：本文件软上限 **~50 行**（一屏读完），新增条款必须同步删除或合并旧条；合入 `main` 做 30 秒减法自检 + `codegraph sync`，里程碑结束做一次减法体检拍板即删。
4. **决策与提案**：仅难以逆转的长期决策记入 `docs/adr/`（只记现行结论、不引过程/轮次编号，见 [ADR-0050](docs/adr/0050-adr-self-contained-and-proposal-rights.md#top)）；模型可随时提 `proposed` ADR，仅硬约束、安全、证据真实性与用户裁定能否决。

<a id="handoff"></a>
## Codex / 反重力与 dsh 交接

- **按判断密度分工**：Codex / 反重力负责算法、根因、接口与决策；dsh 负责执行密集工作（批量实验/论文取数、全量回归与日志初筛、整链采证/录包切片、性能测量、GUI 取证、资料检索归纳、环境杂务）。**执行类**默认委派、不设轮次上限、免自检三问；**调试类**本地离线优先、整链两轮封顶、派发前填[自检三问](.handoff/README.md#top)，调试复验单与大批量取数单分开派发，详见 [ADR-0059](docs/adr/0059-codex-dsh-handoff.md#top)。
- **回报预算、通道与互斥**：`report_to_*` 摘要 ≤30 行、`report.md` 正文 ≤80 行（原始日志/样本只给路径）；算法/逻辑层阻塞时 dsh 必交最小离线复现包。两端 MCP 注册名均为 `dsh-bridge`（分别指向 `dsh-bridge` / `dsh-bridge-antigravity`），回报走 `report_to_codex` / `report_to_antigravity`（不覆盖已有 `report.md`）；派发后即结束本轮，dsh 占用工作树跑实验期间不改同工作树源码或重编 `install/`。
