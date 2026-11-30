"""Configure the full stack's PX4 instance environment and readiness order."""

import os

from launch.actions import ExecuteProcess, TimerAction
from launch.substitutions import FindExecutable, LaunchConfiguration

from agc_sim.launch_gates import start_after_gate
from agc_sim.px4_runtime import prepare_run_root, resource_path, toolchain_paths

from .scene_px4 import WARMUP_INSTANCE


def prepare_px4_environment(ctx, agc_root):
    """PX4 工具链路径 / 可写运行根 / 机型 env / warmup 开关（**不组装 actions**）。"""
    px4_dir, build, px4_bin, agent_bin = toolchain_paths(agc_root)
    run_root = LaunchConfiguration('px4_run_root').perform(ctx['context']).strip()
    instances = tuple(row.spec.px4_instance for row in ctx['allocations'].values()
                      if row.spec.px4_instance is not None)
    if ctx['warmup']:
        instances += (WARMUP_INSTANCE,)
    px4_root = prepare_run_root(run_root, build, instances)
    resources = resource_path(px4_dir)

    c = ctx['context']
    warmup_enable = ctx['warmup']
    warmup_delay_s = float(LaunchConfiguration('px4_warmup_delay_s').perform(c))
    warmup_timeout_s = float(LaunchConfiguration('px4_warmup_timeout_s').perform(c))
    own_px4_delay_s = float(LaunchConfiguration('own_px4_delay_s').perform(c))
    target_px4_delay_s = float(LaunchConfiguration('target_px4_delay_s').perform(c))
    # ADR-0038：就绪门的墙钟上界（**不是**等待时长——就绪即通过）。
    px4_ready_timeout_s = float(LaunchConfiguration('px4_ready_timeout_s').perform(c))
    air_link_timeout_s = float(LaunchConfiguration('air_link_timeout_s').perform(c))
    return {
        'px4_bin': px4_bin, 'px4_root': px4_root, 'resources': resources,
        'warmup_enable': warmup_enable, 'warmup_delay_s': warmup_delay_s,
        'warmup_timeout_s': warmup_timeout_s, 'own_px4_delay_s': own_px4_delay_s,
        'target_px4_delay_s': target_px4_delay_s,
        'px4_ready_timeout_s': px4_ready_timeout_s, 'air_link_timeout_s': air_link_timeout_s,
        'agent_bin': agent_bin,
    }


def px4_startup_gates(ctx, e, own_px4, target_px4):
    """按就绪事件依次启动：己方 PX4 → 目标机 PX4（**永不并发**创建 uXRCE 参与者）。

    链路（每段都有墙钟上界与显式失败，见 ADR-0038）：

        entities_ready（车/目标已确认存在）
          → 启动己方 PX4
          → 等 /fmu/out/vehicle_odometry 新鲜（own 参与者已建立、EKF 在发数据）
          → 启动目标机 PX4（attach 已存在的 target_uav）
    """
    # 就绪门脚本随 `agc_sim` 安装（两个入口都要用，且 agc_air 不得依赖 agc_task：
    # 那会形成 agc_task → agc_air → agc_task 的环，见 ADR-0020 的 #top (b) 包边界）。
    gate_bin = os.path.join(ctx['sim_share'], 'scripts', 'startup_gate.py')
    gate_timeout_s = str(int(e['px4_ready_timeout_s']))
    odom_timeout_s = str(int(e['air_link_timeout_s']))
    # 可选下限（默认 0）：仅供极端负载下人工加保险；**正确性不依赖它**。
    own_floor = float(e['own_px4_delay_s'])
    target_floor = float(e['target_px4_delay_s'])
    world_ready = ['--await', 'entity:agc_world:target_uav',
                   '--await', 'gzservice:/world/agc_world/create']
    if ctx['ground']:
        world_ready.extend(['--await', 'entity:agc_world:agc_car'])
    min_nodes = {'target': '2', 'air': '7'}.get(
        ctx['entities'], LaunchConfiguration('px4_graph_stable_min_nodes'))
    graph_ready = ['--await', ['graph-stable:',
                               LaunchConfiguration('px4_graph_stable_hold_s'), ':', min_nodes]]

    # ① 世界实体就绪 → 己方 PX4
    own_gate = ExecuteProcess(
        cmd=[FindExecutable(name='python3'), gate_bin,
             '--name', 'px4_own_gate',
             '--timeout-s', gate_timeout_s,
             # 判据 = **两个实体都真的在 gz 世界里**（直接查 scene/info）。
             # 为什么不用 `/agc/sim/entities_ready` 话题：那是给外部（run_demo / 排障）
             # 读的呈现层信号；若本门依赖它，就把"实体是否存在"这个事实二次转发成了
             # 一次可能错过的消息投递。查实体本身是同一个事实的更短路径。
             *world_ready,
             # **必须**等 DDS 发现图稳定（节点集合连续数秒不再变化）。
             # 这是旧的 `own_px4_delay_s=25` 真正在保护的东西：整链启动时十几个节点 +
             # 两个 uXRCE Agent 同时上线，此时启动 PX4 会让其 participant 创建撞上发现
             # 风暴，PX4 侧 1 s 硬预算超时 → `create entities failed: participant: 255`
             # → 无 odom / 不 arm / 整链 infra（实体就绪 +12.9 s 就起 PX4
             # 即命中该故障）。判据是可观测的"图不再变化"，不是"过了 25 秒"。
             # 嵌套列表：前缀 + 两个替换必须拼成**同一个** argv 元素
             # （`'…%s…' % LaunchConfiguration(...)` 只会拼出替换对象的 repr）。
             *graph_ready],
        output='screen')
    own_actions = [own_px4] if own_floor <= 0 else [
        TimerAction(period=own_floor, actions=[own_px4])]

    # ② 己方空中链路新鲜 → 目标机 PX4
    target_gate = ExecuteProcess(
        cmd=[FindExecutable(name='python3'), gate_bin,
             '--name', 'px4_target_gate',
             '--timeout-s', odom_timeout_s if ctx['own'] else gate_timeout_s,
             # 判据 = **己方 PX4 的原始链路已在发数据**（`/fmu/out/vehicle_odometry`）。
             # 这一刻之后才创建第二个参与者，二者不会并发（ADR-0027 的错峰理由在此保留）。
             #
             # 为什么不用 `/agc/air/odom`（死锁）：那是 px4_adapter 在
             # **on_activate 之后**才发布的，而 activate 依赖 lifecycle_manager，manager 又
             # 排在本门之后 ⇒ 循环等待。`/fmu/out/*` 由 PX4 经 uXRCE 直发，不经任何 lifecycle
             # 节点，因此它是"own 参与者已建立"的**最短可达**证据。
             *(['--await', 'topic:/fmu/out/vehicle_odometry:3.0',
                '--await', 'entity:agc_world:target_uav'] if ctx['own']
               else world_ready + graph_ready)],
        output='screen')
    target_actions = [target_px4] if target_floor <= 0 else [
        TimerAction(period=target_floor, actions=[target_px4])]

    actions = start_after_gate(target_gate, target_actions, '目标 PX4')
    if ctx['own']:
        actions = start_after_gate(own_gate, own_actions, '己方 PX4') + actions
    return actions
