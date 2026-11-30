<a id="top"></a>
# `scripts/` 目录说明与入口

> 仓库级脚本单树说明（[ADR-0052](../docs/adr/0052-script-single-tree-and-base-lib.md#top)）。不再人工维护逐文件全量清单表，按目录职责查找即可。

## 目录角色

| 目录 | 角色 | 依赖规则 |
|---|---|---|
| [`lib/`](lib/) | 共享基础库（可 import、无 CLI 副作用，按职责拆分不设数量上限） | 只依赖标准库与第三方包 |
| [`checks/`](checks/) | 工程正确性闸门（语法 / 几何 / 配置 / DDS / 构建 / 安全与算法单测） | 可 import `lib/`，不互相 import |
| [`run/`](run/) | 统一入口：冒烟 `run_smoke.py`、整链回归 `run_full_regression.py`、矩阵 `run_regression_matrix.py` | 同上 |
| [`tools/`](tools/) | 长期操作与作者工具（`episode_runner.py`、`adr_index.py`、`dep_audit.py` 等） | 同上 |
| [`demo/`](demo/) | 演示编排与出图（`start.py`、`capture_run.py`、`dds_transport.py` 等） | 同上 |
| [`tracking/`](tracking/) | 跟踪误差与诊断取证工具 | 同上 |
| `temp/` | 一次性临时脚本（不入库，用完即删） | 只 import `lib/` |

<a id="categories"></a>
## 常用入口

黑盒、分级回放及性能基线见[整链排障速查](../docs/conventions/整链排障速查.md#offline-diagnostics)。韧性门禁使用[独立探针](checks/check_resilience_soak.py)：时间戳注入与 bond 核查只需 ROS 节点，三个整链进程故障及浸泡需要 Gazebo/PX4；探针要求私有网络、私有共享内存及宿主用户作用域，不满足即失败，缺失观测不计通过。RSS 门禁约束预热后增长，不代替 Sanitizer。

```bash
# 日常工程冒烟（纯工程门禁：entry / geometry / config / deps / messages / offline / dds / toolchain / buildtype）
./run_demo.sh test
./run_demo.sh test --only offline
./run_demo.sh test --fast --base HEAD  # 只读：按差异挑选离线门禁
./run_demo.sh fast --base HEAD        # 编译、受影响 C++ gtest、离线冒烟
./run_demo.sh test --only cpp_unit    # 只用已经编好的 gtest

# 按需手动核对文档链接与 ADR 索引（不进日常冒烟）
./run_demo.sh test --only docs

# 按需跑实验证据核查（读 experiments/）
./run_demo.sh test --with-evidence

# 定时整链回归 / 里程碑矩阵（启仿真）
python3 scripts/run/run_full_regression.py --list
python3 scripts/run/run_regression_matrix.py --list

# 韧性：时间戳、感知进程、主链命令源、桥断流及 bond；输出目录必须为新建目录
python3 scripts/checks/check_resilience_soak.py --injections all --bond --out /tmp/agc-resilience-faults
# 同进程复位与冷启动夜间浸泡；日常可分别用 10 / 10
python3 scripts/checks/check_resilience_soak.py --resets 30 --episodes 50 --out /tmp/agc-resilience-soak
python3 scripts/checks/check_sanitizers.py --mode asan-ubsan --affected --base HEAD
bash scripts/run/verify_in_docker.sh
```

有逐包编译数据库时，运行 [差异 clang-tidy](checks/check_clang_tidy_diff.py) 检查改动行及头文件的消费翻译单元。数值和状态机纯核可用 [GCC 覆盖率](checks/check_coverage.py) 在独立构建树采集；未插桩的候选头文件在报告中单列，不算作 GCC 可执行行覆盖率。
