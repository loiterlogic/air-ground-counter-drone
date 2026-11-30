# AGC 容器

支持原生 Linux、`linux/amd64`、本机 Docker Engine + Compose v2。宿主不需要 ROS、PX4、CUDA 或已构建的工作区。

```bash
./run_demo.sh --docker doctor                  # 容器内检查，不启动仿真
./run_demo.sh --docker                        # 默认硬件无头 EGL
./run_demo.sh --docker --fidelity-preset accept_gui     # 本机 X11 / XWayland GUI
./run_demo.sh --docker --fidelity-preset eval_headless  # 全链无头评估，不替代 GUI 验收
./run_demo.sh --docker --fidelity-preset minimal_ground # 轻量地面开发/冒烟，不作整链验收
./run_demo.sh --docker --allow-software-render # 仅用于明确接受软件渲染的调试
```

`--gui` / `--headless` 可显式覆盖模式。无头不继承 `DISPLAY`，Gazebo 使用 `--headless-rendering`。入口优先选可用的 NVIDIA 驱动和 NVIDIA Container Toolkit，否则选择 Mesa `/dev/dri/renderD*`，把设备所属组的数字 GID 加入容器。没有可用 GPU 时，除非显式设置 `--allow-software-render`、`AGC_ALLOW_SOFTWARE_RENDER=1` 或 `--gui-render-backend software`，否则不会启动仿真。`--gui-render-backend software` 强制 Mesa 软件渲染；另外两种方式仅授权软件渲染，无 GPU 时才强制。入口在容器内探测 GLX/EGL，并复查本容器新增的 OGRE 日志：探测通过不等于实际使用 GPU，未采集到实际 renderer 不能作硬件验收证据。

GUI 需要宿主的 `xauth`、本机 X11/XWayland socket 和本会话现有的 `XAUTHORITY`（未设置时用 `~/.Xauthority`）。入口仅提取该 `DISPLAY` 的授权到临时私有文件，将它与 X11 socket 目录只读挂载；不运行 `xhost`、不开放 TCP，也不支持远程 `DISPLAY` 或纯 Wayland。X11 cookie 仍授予同一显示会话的访问权，只运行可信镜像。

演示产物写入宿主 `experiments/demo-container/`，不与本机演示共用进程状态。容器使用独立 PID namespace 和 2 GB `/dev/shm`，退出即回收该容器进程；不要使用宿主 `run_demo.sh stop` 操作容器。

## 镜像准备

[工具链镜像](toolchain.Dockerfile)内置 PX4、Gazebo 机模和 Micro XRCE-DDS Agent。[Worker 镜像](worker.Dockerfile)仍固定 Jazzy Desktop Full 基础镜像摘要；ROS Jazzy apt 包按名称安装，不固定滚动仓库的构建时间戳。Noble fmt/spdlog 保留同版本的开发包与运行库。BuildKit 先单独构建 `px4_msgs`，再编译业务包；镜像仍使用 `install/<package>` 布局。

`--docker` 复用工具链 pin 与构建配方对应的镜像，再用 Docker 构建缓存更新默认 `agc-worker:local`（计算配方摘要需要宿主 `python3-yaml`）。可用 `AGC_WORKER_IMAGE` 指定本机已有成品镜像（推荐按摘要拉取，以跳过构建），或用 `AGC_TOOLCHAIN_IMAGE` 显式沿用兼容的工具链镜像。仅使用 Compose 时，先手动准备同一 worker 镜像：

```bash
recipe_hash=$(python3 docker/build-toolchain.py recipe-hash) &&
docker build --platform linux/amd64 -f docker/toolchain.Dockerfile -t "agc-toolchain:$recipe_hash" . &&
AGC_TOOLCHAIN_IMAGE="agc-toolchain:$recipe_hash" docker compose -f docker/compose.workers.yaml build worker-0
```

实验取证时，在容器仍存在（`--rm` 清理前）从本机运行：

```bash
python3 docker/worker_image_evidence.py <容器名或ID> > worker-image.json
```

`image_id` 来自实际容器的最终镜像配置摘要；`repo_digests` 是同一镜像在本机已知的仓库摘要（纯本地构建可能没有），`configured_image` 只是原始引用、不是身份。`dpkg` 包含最终镜像构建时的 `/opt/agc-runtime-packages.txt` 及其 SHA-256；格式和日志的运行时 dpkg 指纹相同，可区分构建时与运行时是否一致。另一台机器复验应使用相同成品仓库摘要并核对 `image_id`，而不是基础镜像摘要、工具链 tag 或可变 worker tag。

可用构建参数 `AGC_UBUNTU_APT_MIRROR` 切换 Ubuntu 软件源；软件包仍由发行版签名校验。开发时若确需使用宿主工具链，可将它显式只读绑定到 `/opt/agc-toolchain`；不要覆盖整个 `/workspace/AGC`。

Builder 与 worker 都显式安装 `ros-jazzy-fastrtps` / `ros-jazzy-fastcdr`。工具链的 `--mode source` 在编译前只按 `dds_versions` 检查 ROS DDS 上游版本（接受 apt 构建时间戳变化），避免编译出不兼容的 Agent。

构建上下文按 `.dockerignore` 白名单带入 `docs/`、`pyproject.toml` 与 `.clang-tidy`（配置引用、pytest 收集与静态检查需要），但**不**含 `toolchain/`、`experiments/` 与 Git 历史。`verify` 镜像因此无法运行依赖这三者的用例：它们以 `AGC_LIGHTWEIGHT_VERIFY=1` 显式跳过并注明原因，不会静默失败。容器内以 root 运行，`perf_event_paranoid` 分支本就不触发。

## 隔离 Worker

[Compose 配置](compose.workers.yaml)的 `worker-0` / `worker-1` 共享同一镜像和 `experiments/` 绑定，各有独立 bridge、Gazebo partition、`/dev/shm` 和 PX4 实例目录。`AGC_WORKER_0_CPUSET=0-3`、`AGC_WORKER_0_MEM_LIMIT=8g` 指定 worker 0 的资源（worker 1 用 `_1_`；按宿主实际 CPU 编号分配）。直接运行时选择 [NVIDIA](compose.nvidia.yaml) 或 [Mesa DRI](compose.dri.yaml) 覆盖；后者要求 `AGC_DRI_RENDER_GID=$(stat -c %g /dev/dri/renderD128)`（按实际节点调整）。

```bash
AGC_SCENE=custom AGC_SEED=42 AGC_RUN_ID=single-42 \
  docker compose -f docker/compose.workers.yaml -f docker/compose.nvidia.yaml run --rm --no-deps -T worker-0
```

默认命令正好执行一个 scene/seed，要求 `AGC_SCENE`、`AGC_SEED`；另接受 `AGC_RUN_ID`、`AGC_CAMPAIGN`、`AGC_BACKEND`、`AGC_STEP_MODE`、`AGC_SIM_RTF`（默认 `2.0`；lockstep worker 拒绝 `auto` 和 `0`，实际倍率按宿主核数和负载标定）。也可在服务名后直接传 `[python3, scripts/tools/episode_runner.py, ...]` 命令参数，或传 `python3 scripts/tools/batch_campaign.py --campaign NAME --resume RUN_ID --worker-only` 消费同一个已初始化的队列。两种方式都写入宿主 `experiments/`，不要重用单任务的 run ID。同一 campaign 内多个 worker 作为队列消费者必须选不同服务；结束后用同一 Compose 项目名执行 `docker compose -f docker/compose.workers.yaml down` 清理网络。

## 隔离验证与开发

```bash
bash scripts/run/verify_in_docker.sh
```

该入口在镜像内编译测试产物，核对实装包清单、运行适用于 `lightweight` 的 L1 门禁和六个 C++ 包的 gtest，再跑 `custom` / `empty_field` / seed 0 的一次无头任务（不把 `yard` 障碍路线的能力回归混入合入冒烟）；任一步失败即退出非零。每次使用单独的 Docker internal bridge（容器内仍有 DDS 组播接口）、独立共享内存，不挂宿主的源码、构建树或产物。它不接入 PX4，不替代双 PX4 整链或 GUI 验收。

```bash
docker build -f docker/worker.Dockerfile --target development -t agc-worker-dev .
docker run --rm -it -e AGC_DEV=1 \
  -v "$PWD/src:/workspace/AGC/src" \
  agc-worker-dev ros2 launch agc_task main.launch.py --show-args
```
