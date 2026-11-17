<a id="top"></a>
# DDS 发现范围与传输：按 `lo` 能力探测，禁止写死 `LOCALHOST`

> **结论**：DDS 发现范围与传输只由一处探测决定，禁止写死 `LOCALHOST`；判据只读内核标志、不靠试发消息；用会失败的测试防复发。

## Status

accepted（2026-11-04）

## 背景

项目曾有一条「环境铁律」：`ROS_AUTOMATIC_DISCOVERY_RANGE` 一律设成 `LOCALHOST`（理由是 `SUBNET` + WSL2 `eth3` 上行会「间歇性全失效」）。该规则写进了排障速查、入口脚本与多处测试，**隐含了一个从未写出的前提**：`lo` 有组播能力。

事实（同一台机、`rmw_fastrtps_cpp`）：

1. **`lo` 没有组播能力**：`/sys/class/net/lo/flags == 0x9`，只有 `UP|LOOPBACK`，无 `IFF_MULTICAST(0x1000)`；`ip link set lo multicast on` 回报 `Operation not permitted`。
2. **成员资格规则**：凭 `0.0.0.0`（Fast DDS 内置发现的用法）加入的组套接字**收不到 `lo` 上的任何组播包**；显式按 `lo` 加入才能收到。`eth3` 正常。
3. **矩阵**（两进程 pub/sub 对拍，数字 = 订阅端收到条数）：

   | 发现范围 | 传输 | 送达 |
   |---|---|---|
   | `SUBNET` | 默认（UDPv4 + SHM） | **0**（发现能配对，用户数据走 UDP 被丢） |
   | `SUBNET` | 仅 `SHM` | **238 ✅** |
   | `SUBNET` | 仅 `UDPv4` | 0 |
   | `LOCALHOST` | `SHM` / `UDPv4` / 默认 | **0 / 0 / 0** |

4. **`LOCALHOST` 是「按拓扑不可靠」，不是「恒废」**：1 发布 ↔ 1 订阅时稳定零送达；1 订阅 ↔ N≥2 发布时偶通。多 participant 并存时被丢弃的组播通告会被其它 participant 的侧信道补上——**这正是「忽好忽坏」的来源**，也解释了为什么用多进程脚本探活会得到「能通」的假阳性。

## 决策

<a id="single-source"></a>
### (a) 单一真源

DDS 发现范围与传输的**唯一决定点**是 `scripts/demo/dds_transport.py`。
禁止在任何其它位置写死 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`。

- `lo` 有 `IFF_MULTICAST` → `LOCALHOST` + 默认传输（原生 Linux 行为**不变**）；
- `lo` 无组播 → `SUBNET` + `FASTDDS_BUILTIN_TRANSPORTS=SHM`（本机唯一稳定组合）；
- 未知（读不到 flags）→ 按"无组播"处理，不得假设有。

显式覆盖：`AGC_DDS_TRANSPORT_POLICY=auto|localhost-udp|subnet-shm|subnet-udp`。

调用方：`run_demo.sh`、`scripts/demo/start.py`、`scripts/demo/doctor.py`、
`scripts/tools/episode_runner.py`、`scripts/run/run_smoke.py`、`src/agc_task/test/test_run_logger_mission_fco.py`。

<a id="no-trial"></a>
### (b) 判据不得靠"试发一条"

选择器**禁止**引入 `rclpy` / `socket` / `subprocess` / `publish`：任何"探活试探"
在多 participant 拓扑下都可能给出假阳性（已实测）。只允许读可核验的内核标志。
由 `scripts/checks/self/test_dds_transport.py` 静态断言守护。

<a id="guard"></a>
### (c) 用会失败的测试防复发，不用文档

新增 `scripts/checks/check_dds_contract.py::case_e_no_hardcoded_localhost`：扫描全仓活跃代码
（`.py/.sh/.bash/.xml/.yaml/.yml`），发现写死即 FAIL；并已加入默认冒烟组 `dds`，
即 `./run_demo.sh test` 每次都跑。

豁免范围仅：`experiments/`（运行证据）、
`build/`/`install/`、策略表自身与其契约测试。断言语境与反引号文档引用不误报。

> **理由**：同一问题已两次付出整轮定位代价，两次都只留下了「文档说明」。文档劝告挡不住复发，改为机制拦截。

<a id="worker"></a>
### (d) worker 隔离与连通性解耦

[ADR-0024](0024-multi-worker-isolation.md#top) 要求 worker **禁 SHM**（`/dev/shm` 不随 netns 隔离）。该要求**不得**实现成「同时写死 `LOCALHOST`」：worker 只覆盖 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`，**发现范围沿用探测结果**。隔离要求成立，且不再在无 `lo` 组播的机器上整链零送达。

## 不做什么

- **不**改 `lo` 的组播标志：本内核回报 `Operation not permitted`，属宿主/内核层，不是项目能修的。
- **不**把 `SHM` 当通用修复：它只在**同主机**多进程间有效，跨机器仍须 UDP。
- **不**用 `pytest.skip` 绕过受影响的测试：其断言本身正确，失败源于本节环境缺陷。
- **不**把 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 当本机修复：实测零送达。
- **不**在本次引入"UDP 绑定具体网卡"的 XML profile 方案：已验证可行（`SUBNET` + 绑定 `eth3`
  的 UDP 白名单，1:1 拓扑 3/3 通过、且不产生 SHM 段），但它要求精确配置
  （`useBuiltinTransports=false`，改回 `true` 即失败），且绑定 DHCP 地址、多网卡选路规则未定。
  留作将来需要**跨机器 UDP** 时的候选，届时新增策略 `nic-udp`。

## 代码位置

- 唯一决定点：`scripts/demo/dds_transport.py`（`AGC_DDS_TRANSPORT_POLICY=auto|localhost-udp|subnet-shm|subnet-udp`）
- 防复发闸门：`scripts/checks/check_dds_contract.py` 的 `case_e_no_hardcoded_localhost`（默认冒烟 `dds` 组）
- 选择器契约测试：`scripts/checks/self/test_dds_transport.py`

## Consequences

- **原生 Linux（`lo` 有组播）行为完全不变**—— 策略探测会选回 `LOCALHOST` + 默认传输。
- 本机（WSL2）从「按文档做必挂」变为「默认就能跑」：`agc_task` ctest 与全量 pytest 全绿，该测试连跑稳定。
- **`SHM` 选中的代价**：本机默认失去跨机器 UDP 能力。跨机器场景需显式覆盖或用将来的 `nic-udp`。
- 判据与实测矩阵见[整链排障速查 2d-2](../conventions/整链排障速查.md#dds-transport)。
- 排查纪律：**判定 DDS 通不通必须用与目标同构的 1:1 拓扑**，多进程探活会骗人。
