# 本地架构升级收尾验收（2026-11-30）

范围：本地工作树及 ROS 2 Jazzy 覆盖层，未提交/推送，未操作云盘。当前工作树含既有未提交改动，结果只适用于本机这一版。未把加载配置、进入 ACTIVE、统计记录落盘与任务终态混为一谈。

## 可复验结果

- 七个受影响 ROS 包构建、整包测试通过：agc_control 22、agc_msgs 50、agc_air 40、agc_sim 16、agc_ground 264、agc_perception 240、agc_task 236，合计 868，0 失败。感知首轮失败，修正合成图像重复使用同一曝光戳的测试输入后、无整链并行的整包复跑通过；不据此推断此前失败都同根。
- `./run_demo.sh test --only entry --only geometry --only config --only deps --only messages --only offline --only dds --only toolchain --only buildtype --only docs`：10/10，59.41 s。`./run_demo.sh doctor`：17 项通过。`git diff --check` 通过。
- Docker 构建配方、命令边界与镜像取证的专项测试通过；实际 `px4_msgs` underlay 与 `agc_msgs` overlay 在独立本地目录构建通过。当前账号无 Docker daemon socket 权限，未执行镜像构建、容器冒烟或双 worker 准入。

## 双 PX4 Gazebo 启动与终态

同一 `custom / seed 0 / full / headless / realtime / sim_rtf 1 / safety on`，只显式替换相机分辨率；两个样本是诊断对照，不是等价或因果检验。

| 分辨率 | bringup | 启动事务 | launch_spawned → ACTIVE | 任务结论 |
| --- | ---: | ---: | ---: | --- |
| [768×768](eval-768-20261130/metrics/report.json) | 18.67 s | 12.17 s | 32.73 s | ACTIVE 后停于 `GROUND_APPROACH`，`wall_watchdog_timeout` |
| [1152×1152 对照](eval-1152-control-20261130/metrics/report.json) | 16.65 s | 11.79 s | 30.34 s | 同样 `wall_watchdog_timeout` |

两次都记录到 `map_valid_false` 和 `CLOCK_ANOMALY`，症状并非只发生在新分辨率；未证明触发条件或因果关系。两次 scope 均先向 launch 发送 SIGINT，最后走 SIGKILL 兜底并确认清场（9.28 / 9.31 s）；`run_logger` 写出部分摘要，终态未锁存。运行参数 `--blackbox off`，未取整链黑匣子，不能验收其落盘。

最小离线诊断：两个 run 的 `metrics/report.json` + `episodes/ep_custom_0/{lifecycle.json,metrics/startup_timeline.json}`；结构化日志位于各自 `log/ep_custom_0.log`。定位正反例的单测见 `src/agc_sim/test/test_step_controller_core.cpp`（0.45 s 错相旧图、10 ms 死区），不是整链地面超时的复现。

## 明确未放行

- 锁步地图 `0.49 s` 仅在 2 Hz / 0.1 s 相位对齐的受控测试通过。若步终点在上次真实地图后 0.492 s、下一图要到 0.500 s 才出，暂停后无法在该步等到新图；因此保留运行默认 `0.55 s`，不把超时报通过。
- 不启用未经全栈复位验证的 warm reuse、多 worker、规模化拓扑或 GUI/无头统计等价。无安全直驱身份的 relay 事件不报 As-of；未实测 FTRT CPU 消融上限、覆盖细杆召回、浸泡或规划器满预算最坏耗时。
