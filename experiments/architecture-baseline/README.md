<a id="top"></a>

# AGC 架构基线

固定接口、参数和运行图，供新算法先做固定输入离线对照，再以同一场景、seed 和配置比较整链收益或退化。[连续验证分层](../../docs/adr/0029-continuous-validation-layers.md#three-layers) · [执行口契约](../../docs/adr/0020-package-boundaries-and-runtime-topology.md#execution-port)

2026-11-30 的本地带注释标签 `baseline-architecture-20261130` 指向 `2f578a2eafdced2de5fd648e4450c1efa0f068da`。`git show baseline-architecture-20261130` 可查对应归档路径和 SHA-256。汇总归档保存原生/容器日志和退出码、镜像 ID、编译器与工具链、ROS/Python/系统包清单、各回合展开配置及原回合归档地址；解包至不同路径逐件核对，61 件、0 不匹配。

| 场景（均为 `empty_field`） | seed | backend / 模式 | 结果 |
|---|---:|---|---|
| `custom` | 0 | `full` / headless / realtime | `TRACKING_SUCCESS`（回合 80.24 s） |
| `timeout_check` | 0 | `full` / headless / realtime | `MISSION_FAILED(TIMEOUT)`，符合负例预期（回合 72.26 s） |
| `custom` | 0 | `lightweight` / headless / lockstep 2.0 | 通过容器正向闭环 |

两次 `full` 就绪后，`/agc/ground/cmd_vel` 的唯一发布端点均归属 `/ground_safety_filter`。原生从空构建树构建 9 包，冒烟 9/9、CTest 87/87、`agc_rl` 124/124、Gazebo 接触正控均通过。容器 8 组冒烟、C++ gtest 与空地闭环通过。这里的预期任务超时不算任务成功；墙钟看门狗超时不算回归通过。未以此验收 GUI、运动矩阵或 `yard` 障碍场景。

## 重建与复验

从标签创建独立干净 worktree。按[工具链文档](../../toolchain/README.md)重建或核验 PX4 与 Agent；本轮从空目录重建 AGC 包，复用经 pin 核对的外部 SITL 二进制，并非重新编译 PX4/Agent。独立 worktree 使用其中的 Agent 二进制，不用可能带原工作区绝对路径的宿主包装脚本。

```bash
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --base-paths src \
  --parallel-workers 2 --symlink-install --cmake-args -G Ninja \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
./run_demo.sh test
./run_demo.sh test --only docs
for pkg in agc_control agc_msgs agc_sim agc_ground agc_perception agc_air agc_task px4_msgs; do
  ctest --test-dir "build/$pkg" --no-tests=error --output-on-failure || exit 1
done
python3 -m pytest -q src/agc_rl/test
python3 scripts/checks/check_contact_channel_live.py
AGC_SINGLE_ISOLATION=required \
AGC_XRCE_AGENT="$PWD/toolchain/Micro-XRCE-DDS-Agent-2.4.3/build_ros/MicroXRCEAgent" \
  python3 scripts/run/run_full_regression.py --campaign full-regression --seed 0 --keep-going --verbose
bash scripts/run/verify_in_docker.sh
```

容器检查名为 `agc-pr`；远端规则、它是否已设为必需、以及 GitHub 托管 runner 的执行未核验。归档文件按[实验产物规范](../../docs/conventions/实验产物规范.md#archive)在本机保留，不随 Git 推送。
