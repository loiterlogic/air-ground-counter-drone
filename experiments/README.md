<a id="top"></a>
# experiments/ — 研究 campaign 索引

> 命名与收录标准见 [ADR-0051](../docs/adr/0051-experiment-naming-and-retention.md#top)；run 落盘、证据与 `_archive/` 见 [ADR-0006](../docs/adr/0006-experiment-artifacts-and-evidence-discipline.md#top)。
> 本目录只保留满足收录标准的 campaign；`_archive/` 是本地不可变证据归档，**不入 git**。

## 收录标准（摘要）

五条全满足才保留：**问题可复用**（服务决策/基线/回归/论文主张/能力边界）、**有引用**（accepted ADR/规范/README/基线）、**可复现**（入口 + `config/` 快照 + 证据 manifest）、**有结论**（带数字，写在 ADR 或 campaign README）、**有完整 run**（至少一个 run 有结构化指标）。

缺任一条：把需要的数字移入 ADR/README 后删除 campaign。`_archive/` 里的 tar 不构成保留理由。完整判据与命名规则见 [ADR-0051](../docs/adr/0051-experiment-naming-and-retention.md#top)。

## campaign 索引

| campaign | 问题 | 状态 | ADR | 入口 |
|---|---|---|---|---|
| [air-tracking-metrics](air-tracking-metrics/README.md#top) | 空中跟踪误差怎么度量、判据怎么定 | closed | [ADR-0009](../docs/adr/0009-perception-truth-derived-and-vision-path.md#top) | [README](air-tracking-metrics/README.md#top) |
| [camera-ownership](camera-ownership/README.md#top) | 相机话题归属与「话题存在 ≠ 有帧」 | closed | [ADR-0030](../docs/adr/0030-nadir-camera-capability.md#top) | [README](camera-ownership/README.md#top) |
| [ground-nav-safety](ground-nav-safety/README.md#top) | 地面导航安全层分级与失联/超龄处置 | closed | [ADR-0010](../docs/adr/0010-safety-thresholds-and-failsafe.md#top) | [README](ground-nav-safety/README.md#top) |
| [gui-headless-determinism](gui-headless-determinism/README.md#top) | 固定 seed 下 GUI/headless 是否确定 | closed | [ADR-0021](../docs/adr/0021-gui-headless-equivalence.md#top) | [README](gui-headless-determinism/README.md#top) |
| [gui-headless-parity](gui-headless-parity/README.md#top) | GUI/headless 等价与 GPU-GUI 影响 | closed | [ADR-0021](../docs/adr/0021-gui-headless-equivalence.md#top) | [README](gui-headless-parity/README.md#top) |
| [mission-eval](mission-eval/README.md#top) | 任务级验收、覆盖矩阵与场景核查 | closed | [ADR-0018](../docs/adr/0018-acceptance-and-coverage-matrix.md#top) | [README](mission-eval/README.md#top) |
| [nadir-camera](nadir-camera/README.md#top) | 下视相机臂 A/B 的出图能力 | closed | [ADR-0030](../docs/adr/0030-nadir-camera-capability.md#top) | [README](nadir-camera/README.md#top) |
| [rl-training](rl-training/README.md#top) | RL 训练与协同/非协同臂对照 | closed | [ADR-0023](../docs/adr/0023-adjudication-record-and-exit.md#top) | [README](rl-training/README.md#top) |
| [target-speed-regime](target-speed-regime/README.md#top) | 目标运动速度区间与驻留包络 | closed | [ADR-0031](../docs/adr/0031-target-motion-and-speed-regime.md#top) | [README](target-speed-regime/README.md#top) |
| [demo](demo/) | 演示产物池（非研究 campaign） | active | — | [`run_demo.sh`](../run_demo.sh#top) |
| [`_archive/`](_archive/) | 本地不可变证据归档（tar + sha256，不入 git） | local | [ADR-0006](../docs/adr/0006-experiment-artifacts-and-evidence-discipline.md#top) | — |

## 命名

- 格式：`^[a-z][a-z0-9]*(-[a-z0-9]+)*$`，长度 2–32，全小写 ASCII 与连字符。
- 名字回答**研究问题**，不是阶段：禁止 `n1`/`n3`/`w6`/`p1`/`s07`/`m0`/`f1`/`g2`/`h0`/`round-` 等阶段/轮次前缀。
- 禁止泛词 `campaign`/`test`/`tmp`/`new`/`final`/`misc`，禁止 `-v2`/`-b` 版本后缀。
- 一个 campaign 只回答一个问题；换问题就新开目录。同题重跑用不同 run；确需并存才加 `-YYYYMMDD`。

## run 布局

```
experiments/<campaign>/
├── README.md            # 问题、入口、run 表、带数字结论、保留理由
├── <run_id>/            # 一次运行一个目录，格式见 ADR-0006
│   ├── config/          # 参数快照、git/工具链指纹（入库）
│   ├── metrics/         # 结构化指标（入库）
│   ├── log/ bag/ figures/  # 按 ADR-0006 与 .gitignore 处理
└── preregistration/     # 预登记（若该 campaign 有）
```

## 新增/迁移 campaign

1. 先确认问题能过五条收录标准；过不了就不要建目录。
2. 按命名规则建 `experiments/<name>/`，run 落盘按 ADR-0006。
3. 写 `README.md`（问题/假设、场景与参数范围、入口、run 表、带数字结论、ADR 链接、保留理由）。
4. 更新本文件的索引表；跑 `python3 scripts/checks/check_experiments_index.py`（脚本单树迁移后提供，见 [ADR-0052](../docs/adr/0052-script-single-tree-and-base-lib.md#top)）。