#!/usr/bin/env python3
"""target_driver —— 目标机 PX4 脚本化驱动（episode 起点协议见 ADR-0014）。

目标机为**第二个 PX4 SITL 实例**（attach 到模型 `target_uav`）。本节点经 uXRCE / `px4_msgs`
以 Offboard 驱动其运动：`static`（悬停）/ `linear`（匀速直线）/ `maneuver`（圆周机动）/
`epicycle`（**漂移轨道**，ADR-0031：绕 `radius_m` 圆轨道转、圆心以 `drift_amplitude_m` /
`drift_period_s` 缓慢漂移）/ `irregular`（**确定性多频有界轨迹**，ADR-0031：7 个互不通约的
正弦分量叠加，表观不规则但逐点可复现）。
仅命令**目标机**，不触碰己方机 / 车（契约 [唯一执行口]）。

话题：`/<ns>/fmu/{in,out}/*`（ns 由 launch 单一设置，默认 `px4_1`）。
NED 约定：PX4 本地系为 NED（z 向下），故高度目标用 `-cruise_alt_m`（相对 **episode 原点**，
见 ADR-0014：`origins_` 取启动复位后、首次武装前的 odom；它**不是**世界 ENU 高度）。

H0（2026-11-02）高度语义：`cruise_alt_m` 是**唯一**巡航高度输入，语义 = 相对 episode 原点的
上升量（m，向上为正）。`alt_m` 仅为**弃用别名**；两者同时显式且不等 → 拒绝启动。
**绝对世界巡航高度 = 原点世界高度 + cruise_alt_m**，而原点世界高度由 EKF 初始化决定、
跨 run 不可复现（实测 `gt_z − (−ned_z)` 在 −0.50…+0.44 m 漂移）——故**不得**把本参数当世界高度。
世界放置值见 `config/spawn_layout.yaml` 的 `target.z`（PX4 attach 前的瞬态，不是巡航高度）。

 episode 起点协议（ADR-0014）：
 * **预热独立于 episode 计时**：节点启动即记 `warmup_t0_`；`tw = now - warmup_t0_`，`tw > 1 s` 才请求
    ARM，已解锁且非 OFFBOARD(`14`) 则请求 `SET_NAV_STATE=OFFBOARD`（按 `arm_retry_s` 重试）。
 **预热时间不进入轨迹参数 t**。
 * **episode epoch**：订阅 `<epoch_topic>`（`std_msgs/Int32`，depth1 + RELIABLE + TRANSIENT_LOCAL）。
 **epoch 前进 = 新 episode**：保留起飞原点，清 `t0_`、链路中断和终止状态，重新打开相位门控。
  * **起点协议**：预热 → 进入起始位姿（`_target(0)`）→ 确认稳定（`dist(pos, start) <= start_tol_m`
 且 `speed <= start_vel_eps_mps` 持续 `start_dwell_s`）→ 记 `t0_`（episode t=0）。
 **未进入 episode（`t0_ is None`）setpoint 恒定 = 起始位姿（悬停保持，不推进）**。
 * **切入 / 运行区边界**：`maneuver` 的 t=0 setpoint 落在圆周定义点 `(ox+r, oy)`（不从原点起跳）；
 `epicycle` 的 t=0 setpoint 落在 `(ox+r, oy+A)`（同样是定义点，`sin0=0/cos0=1`）；
 `irregular` 的 t=0 落在相位决定的 `_target(0)`（无定义点约束，起点协议照样以它为常量保持）；
 setpoint 水平离原点超过 `run_region_radius_m`（>0 生效）→ 夹持到边界并置 `terminated_`（越界终止，不外推）。
 **起点协议与"切线速度非零"不冲突**（ADR-0031）：`t0_ is None` 期间发的是 `_start_pose`（常量），
 机体收敛到该点后 `speed → 0`，故 `speed <= start_vel_eps_mps` 仍能满足；
 轨迹的切线速度只在 `t0_` 记录**之后**才被真正执行。
 * **CLEAR 重基准**：链路中断解除时把暂停时长加回 `t0_`，使参考从链路中断发生时刻**连续**续上（不跳变）。

（ADR-0015）：链路中断授权收敛到**单一裁决者** `link_loss_monitor`。本节点**只消费**其产出的**已校验授权事件**
（`/agc/task/link_loss_state`，`std_msgs/String`）；**不直订**任何原始链路中断命令话题（原直订路径已移除）。
`link_lost_`（→ 停发 Offboard 流）**仅由该已校验事件驱动**。（ADR-0015）：停发 Offboard 流触发
PX4 的 **offboard-loss** 行为（由运行时锁定的 `COM_OF_LOSS_T` / `COM_OBL_RC_ACT` 决定），**非**
data-link-loss（`NAV_DLL_ACT`）；二者为不同机制，本节点不主张「数据链被切断」。
"""

import hashlib
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from agc_control.qos_profiles import (
    QosEventMonitor,
    event_reliable_qos,
    px4_in_qos,
    px4_out_qos,
    sensor_stream_qos,
    state_latched_qos,
)

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)
from std_msgs.msg import Int32, String

try:                              # agc_msgs 在 ROS 环境下才有；纯数值测试注桩时缺席
    from agc_msgs.msg import AgcTaskState
except Exception:                 # noqa: BLE001
    AgcTaskState = None

try:                              # 己方机 odom（`nav_msgs/Odometry`）——仅用于起步闸门
    from nav_msgs.msg import Odometry
except Exception:                 # noqa: BLE001
    Odometry = None

# 目标机「等三个机器就绪」时认的 task 状态：任务层已进入 GROUND_APPROACH 表示
# **车已收到地面命令回路、己方机已完成 release_control 并接管**（task_manager 的 start
# 事务里 waitAirHover + release_control 都在进入 active 之前完成）。见 ADR-0014。
_TASK_GROUND_APPROACH = 3

OFFBOARD_NAV_STATE = VehicleStatus.NAVIGATION_STATE_OFFBOARD  # 14

# ADR-0031：`irregular` 的**固定频谱**，逐项 `(ω rad/s, r m, θ deg)`。
# `r` 是该项椭圆半径（`a²+b²` 的平方根），`θ` 决定 x/y 振幅分配：
# `a = r·cosθ`、`b = r·sinθ`。频率取互不通约的值（0.15…1.29 rad/s，周期 4.9…41.9 s），
# 使任务窗口内不出现重复模式。**此为标定表，改动必须重跑运动学闸门并更新 ADR-0031 的数值。**
IRREGULAR_SPECTRUM = (
    (0.15, 0.58, 45.0),
    (0.31, 0.48, 20.0),
    (0.47, 0.39, 70.0),
    (0.61, 0.30, 125.0),
    (0.79, 0.23, 190.0),
    (1.03, 0.16, 250.0),
    (1.29, 0.10, 320.0),
)


def _phase_unit(seed, i, k):
    """确定性相位样本 ∈ [0,1)：同一 `(seed, i, k)` 恒得同一值（SHA-256 定值）。"""
    h = hashlib.sha256(f'{seed}:{i}:{k}'.encode()).digest()
    return int.from_bytes(h[:8], 'big') / 2.0 ** 64


def irregular_terms(seed):
    """展开 `IRREGULAR_SPECTRUM` 为 `(ω, a, b, φ, ψ)` 元组；seed 只平移相位、不改幅频。

    幅频与 seed 无关 ⇒ 位移 / 速度 / 加速度 / jerk 的解析上界对**任意 seed** 成立，
    换 seed 不会突破安全包络（ADR-0031）。
    """
    terms = []
    for i, (w, r, theta) in enumerate(IRREGULAR_SPECTRUM):
        th = math.radians(theta)
        terms.append((
            w, r * math.cos(th), r * math.sin(th),
            2.0 * math.pi * _phase_unit(seed, i, 0),
            2.0 * math.pi * _phase_unit(seed, i, 1),
        ))
    return tuple(terms)


def _qos():
    """PX4 uXRCE-DDS `/fmu/out/*` 显式适配（单一真源：`agc_control.qos_profiles.px4_out_qos`）。"""
    return px4_out_qos()


def _epoch_qos():
    """epoch / 状态锁存 QoS（单一真源：`agc_control.qos_profiles.state_latched_qos`）。"""
    return state_latched_qos()


class IntruderDriver(Node):
    def __init__(self):
        super().__init__('target_driver')
        self.ns_ = self.declare_parameter('px4_ns', 'px4_1').value
        self.motion_ = self.declare_parameter('motion', 'static').value
        # ---- H0：巡航高度**单一权威输入** ----
        # `cruise_alt_m` = 目标相对 **episode 原点** 的巡航高度（m，向上为正）；这是唯一有效来源。
        # `alt_m` 降级为**弃用别名**（旧配置/历史 run 兼容），仅在 `cruise_alt_m` 未显式给出时生效。
        # 二者**同时显式给出且不相等** → 拒绝启动：那正是 H0 要消除的"两个同值参数各自承担语义"。
        self.cruise_alt_m_ = float(self.declare_parameter('cruise_alt_m', float('nan')).value)
        self.alt_m_alias_ = float(self.declare_parameter('alt_m', float('nan')).value)
        self.alt_m_ = self._resolve_cruise_alt()
        self.v_ = self.declare_parameter('speed_mps', 1.0).value
        self.radius_ = self.declare_parameter('radius_m', 6.0).value
        # ---- ADR-0031：`epicycle`（漂移轨道）的两个专有参数 ----
        # ⚠ 命名纪律：`drift_amplitude_m` 是**圆心**的漂移幅度，**不是**轨道半径；
        # 轨道半径仍是 `radius_m`。两者语义不同、量级不同，**不得**混读为一个"半径"。
        # 取 0.6 m / 30 s ⇒ 圆心漂移速度 2πA/T = 0.126 m/s，仅占轨道速度 1.0 m/s 的 13%。
        # 两者只在 `motion == 'epicycle'` 时被读取；其余三种运动**不受影响**（A2 回归）。
        self.drift_amplitude_m_ = float(self.declare_parameter('drift_amplitude_m', 0.6).value)
        self.drift_period_s_ = float(self.declare_parameter('drift_period_s', 30.0).value)
        # ---- ADR-0031：`irregular`（确定性多频有界轨迹）的种子 ----
        # 只决定 7 个分量的相位；幅频由 `IRREGULAR_SPECTRUM` 固定 ⇒ 上界与 seed 无关。
        self.irregular_seed_ = int(self.declare_parameter('irregular_seed', 0).value)
        self.irregular_terms_ = irregular_terms(self.irregular_seed_)
        self.rate_hz_ = self.declare_parameter('rate_hz', 20.0).value
        self.arm_retry_s_ = self.declare_parameter('arm_retry_s', 2.0).value
        # 目标 sys id：目标机 PX4 实例 1 → MAV_SYS_ID = px4_instance+1 = 2
        self.target_system_ = int(self.declare_parameter('target_system', 2).value)
        # 起点协议参数（ADR-0020 的 #params 单一注入，节点不得覆写）
        self.start_tol_m_ = float(self.declare_parameter('start_tol_m', 0.4).value)
        self.start_vel_eps_mps_ = float(self.declare_parameter('start_vel_eps_mps', 0.35).value)
        self.start_dwell_s_ = float(self.declare_parameter('start_dwell_s', 0.5).value)
        self.run_region_radius_m_ = float(self.declare_parameter('run_region_radius_m', 15.0).value)
        self.epoch_topic_ = self.declare_parameter('epoch_topic', '/agc/scenario/reset_epoch').value
        self.validation_entities_ = self.declare_parameter('validation_entities', '').value
        self.validation_run_id_ = self.declare_parameter('validation_run_id', '').value
        if self.validation_entities_ not in ('', 'target', 'air'):
            raise ValueError('validation_entities must be empty, target or air')

        self.qos_monitor_ = QosEventMonitor(self)
        p = f'/{self.ns_}/fmu'
        self.pub_ocm_ = self.create_publisher(
            OffboardControlMode, f'{p}/in/offboard_control_mode', px4_in_qos(),
            event_callbacks=self.qos_monitor_.pub_callbacks(f'{p}/in/offboard_control_mode'))
        self.pub_sp_ = self.create_publisher(
            TrajectorySetpoint, f'{p}/in/trajectory_setpoint', px4_in_qos(),
            event_callbacks=self.qos_monitor_.pub_callbacks(f'{p}/in/trajectory_setpoint'))
        self.pub_cmd_ = self.create_publisher(
            VehicleCommand, f'{p}/in/vehicle_command', px4_in_qos(),
            event_callbacks=self.qos_monitor_.pub_callbacks(f'{p}/in/vehicle_command'))
        self.sub_odom_ = self.create_subscription(
            VehicleOdometry, f'{p}/out/vehicle_odometry', self._on_odom, px4_out_qos(),
            event_callbacks=self.qos_monitor_.sub_callbacks(f'{p}/out/vehicle_odometry'))
        self.sub_st_ = self.create_subscription(
            VehicleStatus, f'{p}/out/vehicle_status', self._on_status, px4_out_qos(),
            event_callbacks=self.qos_monitor_.sub_callbacks(f'{p}/out/vehicle_status'))
        # 只消费 link_loss_monitor 的**已校验授权事件**（非原始命令）→ 停止 Offboard 流
        # （停发 Offboard 流 → 触发 PX4 offboard-loss 行为，非 data-link-loss）
        self.link_loss_state_topic_ = self.declare_parameter(
            'link_loss_state_topic', '/agc/task/link_loss_state').value
        self.sub_link_loss_state_ = self.create_subscription(
            String, self.link_loss_state_topic_, self._on_link_loss_state, event_reliable_qos(),
            event_callbacks=self.qos_monitor_.sub_callbacks(self.link_loss_state_topic_))
        # episode epoch（新 episode 起点 / 时间 / 链路中断态复位）
        if self.validation_entities_:
            self.validation_epoch_pub_ = self.create_publisher(
                String, '/agc/sim/validation_epoch', state_latched_qos(),
                event_callbacks=self.qos_monitor_.pub_callbacks('/agc/sim/validation_epoch'))
        else:
            self.sub_epoch_ = self.create_subscription(
                Int32, self.epoch_topic_, self._on_epoch, state_latched_qos(),
                event_callbacks=self.qos_monitor_.sub_callbacks(self.epoch_topic_))

        # 预热时钟：**独立于** episode 计时（节点启动即起算）
        self.warmup_t0_ = self._now_us()
        # episode 状态
        self.origins_ = None
        self.origin_locked_ = False
        self.t0_ = None
        self.episode_armed_ = bool(self.validation_entities_)
        self.last_epoch_ = 0 if self.validation_entities_ else None
        self.stable_since_ = None
        self.terminated_ = False
        # 观测
        self.have_odom_ = False
        self.pos_ = None
        self.speed_ = None
        self.armed_ = False
        self.nav_state_ = 0
        self.offboard_at_ = None
        self.last_arm_ = None
        # 链路中断
        self.link_lost_ = False
        self.link_loss_on_us_ = None
        self.dt_ = 1.0 / self.rate_hz_
        # ---- 起步闸门：等**三个机器**都就绪再开始按轨迹飞（ADR-0014）----
        # 病灶：目标机原先只要自身起始位姿稳定就记 `t0_` 开始飞，而己方机此时还在起飞、
        # 车还没收到地面命令回路。大包络轨迹下目标机几秒就跑出几十米，己方机与车
        # 起步即落后，整局追不上（实测 sparse_survey：车 224 s 只走 8.8 m → TIMEOUT）。
        # 现改为：自身稳定 **且** 任务层已进入 `GROUND_APPROACH`（该状态意味着
        # task_manager 的 start 事务已完成 waitAirHover + release_control）才记 `t0_`。
        self.gate_on_task_state_ = bool(
            self.declare_parameter('start_gate_on_task_state', True).value)
        self.task_state_topic_ = self.declare_parameter(
            'task_state_topic', '/agc/task/state').value
        self.gate_timeout_s_ = float(
            self.declare_parameter('start_gate_timeout_s', 120.0).value)
        # 双方**到达巡航高度**才放行：任务层 `waitAirHover` 只等己方机爬升 2.3 m，
        # 那一刻它离 14 m 巡航高度还差十几米，目标机一起飞就拉开距离（实测 69 s 内
        # 目标机走 68 m、车只走 11 m）。故闸门再加一条硬判据：己方机 z 与目标机 z
        # 都到各自巡航高度（容差 `start_gate_alt_tol_m`）。
        self.gate_own_alt_m_ = float(
            self.declare_parameter('start_gate_own_alt_m', 0.0).value)   # 0 = 不检查己方机
        self.gate_alt_tol_m_ = float(
            self.declare_parameter('start_gate_alt_tol_m', 1.0).value)
        self.own_odom_topic_ = self.declare_parameter(
            'own_odom_topic', '/agc/air/odom').value
        self.own_z_ = None
        self.own_odom_rx_us_ = None
        self.own_alt_ok_ = False
        self.task_state_ = None
        self.gate_open_ = False
        self.gate_t0_us_ = None
        self.gate_warned_ = False
        if not self.validation_entities_ and self.gate_on_task_state_ and AgcTaskState is not None:
            self.sub_task_state_ = self.create_subscription(
                AgcTaskState, self.task_state_topic_, self._on_task_state, state_latched_qos(),
                event_callbacks=self.qos_monitor_.sub_callbacks(self.task_state_topic_))
        if (self.validation_entities_ == 'air' or (
                not self.validation_entities_ and self.gate_on_task_state_
                and self.gate_own_alt_m_ > 0.0)) and Odometry is not None:
            self.sub_own_odom_ = self.create_subscription(
                Odometry, self.own_odom_topic_, self._on_own_odom, sensor_stream_qos(),
                event_callbacks=self.qos_monitor_.sub_callbacks(self.own_odom_topic_))
        # H0-回归：**odom 未到达的静默超时**诊断。
        # 病灶：`_tick` 在 `have_odom_/origins_` 未就绪时**静默 return**，节点看起来"活着"
        # 却从不 ARM——s04 抬高度中目标机因此全程停在地面，而日志里**一条错误都没有**
        # （3 分钟 AIR_SEARCH 才被发现）。现改为：超时后周期性 WARN + 一次性 ERROR 说明原因。
        self.odom_deadline_s_ = 20.0      # 超过此秒数仍无 odom → ERROR（不自杀，只大声报）
        self.last_odom_warn_ = None

        self.create_timer(self.dt_, self._tick)
        self.get_logger().info(
            f'target_driver: ns={self.ns_} motion={self.motion_} '
            f'cruise_alt={self.alt_m_}m (source={self.cruise_alt_source_}) '
            f'speed={self.v_} radius={self.radius_} R_run={self.run_region_radius_m_}'
            + (f' drift_amp={self.drift_amplitude_m_}m drift_period={self.drift_period_s_}s'
               if self.motion_ == 'epicycle' else '')
            + (f' irregular_seed={self.irregular_seed_}'
               if self.motion_ == 'irregular' else ''))

    # ---- callbacks ----
    def _resolve_cruise_alt(self):
        """H0：把 `cruise_alt_m` / `alt_m` 收敛成**唯一**巡航高度，非法即拒绝启动。

 规则（与 `config/scenarios.yaml` 场景覆盖、`base.yaml` 基参的合并口径一致）：
 1. `cruise_alt_m` 显式给出（非 NaN）→ 用它；
 2. 否则 `alt_m` 显式给出（非 NaN）→ 用它（弃用别名，仅兼容）；
 3. 两者都显式且**不相等**（容差 1e-9）→ 拒绝启动（歧义叠加，必须由场景/config 消解）；
 4. 都没有 → 拒绝启动（不静默取缺省值：缺省值会让"没配置"看起来像"配置了 2.0"）。

 返回值必须是**有限正数**；NaN / ±Inf / ≤0 一律拒绝——高度 0 意味着目标贴地，
 在本任务的"空中目标"语义下不是合法巡航高度，且会让感知判据静默失真。
        """
        c, a = self.cruise_alt_m_, self.alt_m_alias_
        c_set, a_set = not math.isnan(c), not math.isnan(a)
        if c_set and a_set:
            if abs(c - a) > 1e-9:
                raise RuntimeError(
                    'cruise_alt_m=%r 与已弃用别名 alt_m=%r 同时给出且不相等 → 拒绝启动'
                    '（H0：巡航高度只能有一个有效来源，见 docs/conventions/飞行高度分层与按地图定高.md#layers）'
                    % (c, a))
            value, source = c, 'cruise_alt_m(+alt_m 一致)'
        elif c_set:
            value, source = c, 'cruise_alt_m'
        elif a_set:
            value, source = a, 'alt_m(弃用别名)'
        else:
            raise RuntimeError(
                'cruise_alt_m / alt_m 均未给出 → 拒绝启动'
                '（H0：巡航高度必须由 config 或场景显式给定，不得静默取缺省）')
        if not math.isfinite(value) or value <= 0.0:
            raise RuntimeError(
                '巡航高度 %r 非有限正数（NaN/±Inf/≤0）→ 拒绝启动（来源 %s）' % (value, source))
        self.cruise_alt_source_ = source
        return float(value)

    def _now_us(self):
        return int(self.get_clock().now().nanoseconds / 1000)

    def _on_odom(self, m: VehicleOdometry):
        pos = tuple(m.position)
        if not all(math.isfinite(value) for value in pos):
            return
        self.have_odom_ = True
        self.pos_ = pos
        self.speed_ = math.sqrt(m.velocity[0] ** 2 + m.velocity[1] ** 2 + m.velocity[2] ** 2)
        if self.last_epoch_ is not None and not self.origin_locked_:
            first = self.origins_ is None
            self.origins_ = self.pos_
            if first:
                self.get_logger().info(f'odom origin (NED) = {self.origins_}')
            if self.armed_:
                self.origin_locked_ = True
                self.get_logger().info(f'odom origin locked on arm (NED) = {self.origins_}')

    def _on_status(self, m: VehicleStatus):
        self.nav_state_ = m.nav_state
        self.armed_ = (m.arming_state == 2)  # ARMING_STATE_ARMED
        if self.armed_ and not self.origin_locked_ and self.origins_ is not None:
            self.origin_locked_ = True
            self.get_logger().info(f'odom origin locked on arm (NED) = {self.origins_}')

    def _on_epoch(self, m: Int32):
        """新 episode 重启轨迹相位，飞行中的目标仍使用首次起飞基准。"""
        val = int(m.data)
        if val > 0 and (self.last_epoch_ is None or val > self.last_epoch_):
            self.last_epoch_ = val
            self.t0_ = None
            self.episode_armed_ = True
            self.stable_since_ = None
            self.terminated_ = False
            self.link_lost_ = False
            self.link_loss_on_us_ = None
            # 新 episode 重开闸门（上一 episode 的 GROUND_APPROACH 不得沿用）
            self.gate_open_ = False
            self.gate_t0_us_ = None
            self.gate_warned_ = False
            self.get_logger().info(f'episode phase reset (epoch={val})')

    def _on_own_odom(self, m):
        """己方机世界 ENU z（`nav_msgs/Odometry`）：起步闸门用它判「已到巡航高度」。"""
        self.own_z_ = float(m.pose.pose.position.z)
        self.own_odom_rx_us_ = self._now_us()
        if self.gate_own_alt_m_ > 0.0 and not self.own_alt_ok_:
            if self.own_z_ >= self.gate_own_alt_m_ - self.gate_alt_tol_m_:
                self.own_alt_ok_ = True
                self.get_logger().info(
                    f'己方机到达巡航高度：z={self.own_z_:.2f} m '
                    f'(目标 {self.gate_own_alt_m_:.2f}±{self.gate_alt_tol_m_:.2f})')

    def _on_task_state(self, m):
        """只**记录**任务层状态；放行与否**唯一**由 `_gate_ready` 判定（ADR-0014）。

 病灶（2026-11-18）：本回调曾在 `task_state>=GROUND_APPROACH` 时直接置 `gate_open_=True`，
 绕过了 `_gate_ready` 里的高度判据——日志显示"闸门打开"时己方机 z 只有 1.85 m
 （巡航高度 14 m），目标机提前起飞、整局追不上。置位**只允许**在 `_gate_ready` 内发生。
        """
        self.task_state_ = int(m.state)

    def _on_link_loss_state(self, m: String):
        """消费 link_loss_monitor 的**已校验授权事件**（`LINK_LOSS_*` = 授权，`LINK_LOSS_NONE`/空 = 释放）。"""
        key = m.data.strip().upper()
        link_lost = key not in ('', 'LINK_LOSS_NONE')
        now = self._now_us()
        if link_lost and not self.link_lost_:
            self.link_loss_on_us_ = now
            self.get_logger().warn(
                f'jam event {key}: STOP offboard stream '
                f'(→ PX4 offboard-loss, per COM_OF_LOSS_T/COM_OBL_RC_ACT; NOT data-link-loss NAV_DLL_ACT)')
        elif not link_lost and self.link_lost_:
            # CLEAR 重基准：把暂停时长加回 t0_，恢复后参考从链路中断发生时刻连续续上（不跳变）
            if self.link_loss_on_us_ is not None and self.t0_ is not None:
                pause = now - self.link_loss_on_us_
                self.t0_ += pause
                self.get_logger().warn(f'jam CLEAR (rebaseline pause={pause * 1e-6:.3f}s)')
            else:
                self.get_logger().warn(f'jam off ({key}): resume')
            self.link_loss_on_us_ = None
        self.link_lost_ = link_lost

    # ---- control ----
    def _send_cmd(self, command, p1=0.0, p2=0.0, p3=0.0, p4=0.0, p5=0.0, p6=0.0, p7=0.0):
        c = VehicleCommand()
        c.timestamp = self._now_us()
        c.command = command
        c.param1, c.param2, c.param3, c.param4 = p1, p2, p3, p4
        c.param5, c.param6, c.param7 = p5, p6, p7
        c.target_system = self.target_system_     # 本实例 sys id（px4_instance+1）
        c.target_component = 1
        c.source_system = 1
        c.source_component = 1
        c.from_external = True
        self.pub_cmd_.publish(c)

    def _traj_offset(self):
        """轨迹在 t=0 处的水平偏移 `(x0, y0)`（相对 `origins_`）。

  `_start_pose()` 已改为**出生点**，因此每条运动都必须减去自己的 `p(0)` 偏移，
  使 `_target(0)` 与出生点逐位一致。对 `static` / `linear`（p(0)==出生点）返回 `(0,0)`
  ⇒ 逐值不变；`maneuver` / `epicycle` / `irregular` 返回各自的定义点偏移。

  为什么不用缓存：`_target` 是纯函数且每拍调用一次，这里再算一遍比引入可变状态更安全
  （ADR-0031 要求"求值不依赖调用顺序"）。
        """
        m = self.motion_
        if m == 'maneuver':
            return self.radius_, 0.0
        if m == 'epicycle':
            return self.radius_, self.drift_amplitude_m_
        if m == 'irregular':
            x0 = sum(a * math.sin(ph) for _w, a, _b, ph, _ps in self.irregular_terms_)
            y0 = sum(b * math.cos(ps) for _w, _a, b, _ph, ps in self.irregular_terms_)
            return x0, y0
        return 0.0, 0.0

    def _target(self, t):
        """返回基于 `origins_` 的 Offboard 位置目标（NED）：static / linear / maneuver / epicycle / irregular。

 `epicycle`（ADR-0031 中等复杂度基线）——**漂移轨道**：绕半径 `radius_m` 的圆轨道转，
 同时**圆心**以幅度 `drift_amplitude_m`、周期 `drift_period_s` 缓慢漂移。解析式：

            c(t) = o + A·(sin(ω_c·t), cos(ω_c·t))，  ω_c = 2π/T_drift
            p(t) = c(t) + r·(cos(ω_o·t), sin(ω_o·t))，ω_o = v / r

 取 `A=0.6 / T=30 / r=1.8 / v=1.0` ⇒ 峰值上界 `A·ω_c + r·ω_o = 1.126 m/s ≤ 1.206`。

 `irregular`（ADR-0031 主实验）——**确定性多频有界轨迹**：

            p(t) = o + Σᵢ [ aᵢ·sin(ωᵢt + φᵢ), bᵢ·cos(ωᵢt + ψᵢ), 0 ]

 7 个互不通约分量（4–8 项区间内），幅频固定、相位由 `irregular_seed` 派生。性质：
          * **表观不规则、任务窗口内不重复**：频率比非简单整数比，120 s 窗口内不复现姿态。
  * **C∞ 连续**：正弦组合处处光滑，无顶点 / 速度阶跃 / 曲率跳变。
  * **有界**：`max|p−o| ≤ √((Σ|aᵢ|)² + (Σ|bᵢ|)²) = 2.10 m`（逐轴 L1 上界，三角不等式）。
  * **限速**：`|dp/dt| ≤ Σ rᵢωᵢ = 1.078 m/s`，`|a| ≤ Σ rᵢωᵢ² = 0.737`，`|j| ≤ Σ rᵢωᵢ³ = 0.628`。
  * **与 seed 无关的安全包络**：幅频固定、seed 只平移相位 ⇒ 上述上界对任意 seed 成立。
  * **高度固定**：z 与其余运动相同（不加 z 抖动，避免吃掉判定余量）。

 既有三支（static / linear / maneuver）**逐字未改**——历史基线不得回归（A2）。
        """
        ox, oy, oz = self.origins_
        z = oz - self.alt_m_          # NED 向下 → -alt 表示上升 alt（相对 episode 原点）
        if self.motion_ == 'linear':
            return ox, oy + self.v_ * t, z
        if self.motion_ == 'maneuver':
            th = (self.v_ / max(self.radius_, 1e-3)) * t
            x0, y0 = self._traj_offset()
            return (ox + self.radius_ * math.cos(th) - x0,
                    oy + self.radius_ * math.sin(th) - y0, z)
        if self.motion_ == 'epicycle':
            wc = 2.0 * math.pi / max(self.drift_period_s_, 1e-3)   # 圆心漂移角频率
            wo = self.v_ / max(self.radius_, 1e-3)                 # 轨道角频率
            cx = ox + self.drift_amplitude_m_ * math.sin(wc * t)
            cy = oy + self.drift_amplitude_m_ * math.cos(wc * t)
            x0, y0 = self._traj_offset()
            return (cx + self.radius_ * math.cos(wo * t) - x0,
                    cy + self.radius_ * math.sin(wo * t) - y0, z)
        if self.motion_ == 'irregular':
            x = y = 0.0
            for w, a, b, ph, ps in self.irregular_terms_:
                x += a * math.sin(w * t + ph)
                y += b * math.cos(w * t + ps)
            # 起点归零：`_start_pose()` 已改为出生点，轨迹须在 t=0 处接上它。
            x0, y0 = self._traj_offset()
            return ox + x - x0, oy + y - y0, z
        return ox, oy, z              # static：悬停

    def _apply_region(self, tgt):
        """运行区边界：水平离 `origins_` 超过 R（>0 生效）→ 夹持到边界并置 `terminated_`（仅日志一次）。"""
        R = self.run_region_radius_m_
        if R is None or R <= 0.0:
            return tgt
        ox, oy = self.origins_[0], self.origins_[1]
        dx, dy = tgt[0] - ox, tgt[1] - oy
        d = math.hypot(dx, dy)
        if d > R:
            if not self.terminated_:
                self.terminated_ = True
                self.get_logger().error(f'[boundary] run region reached R={R:.2f} (d={d:.2f})')
            k = R / d
            return ox + dx * k, oy + dy * k, tgt[2]
        return tgt

    def _start_pose(self):
        """起始位姿 = **出生点**（episode 原点 + 巡航高度），轨迹在 t=0 处接上它（ADR-0014）。

 病灶（2026-11-18）：旧实现是 `_target(0)`。对 `epicycle` 而言那是圆周定义点
 `(ox+r, oy+A)`——`sparse_survey` 的 r=24 ⇒ 目标机**起飞第一秒就要平移 24 m** 才上轨道，
 这一段由 PX4 位置环执行、不受 1.0 m/s 限速，表现为"一飞起来就逃逸"。
 现改为出生点，并让 `_target(t)` 减去 `p(0)` 的偏移（见 `_target` 的 `_traj_offset`）。
 对 `static` / `linear` 等 p(0)==出生点的运动，偏移为 0 ⇒ **逐值不变**。
        """
        if self.origins_ is None:
            return self._apply_region(self._target(0.0))
        ox, oy, oz = self.origins_
        return self._apply_region((ox, oy, oz - self.alt_m_))

    def _gate_ready(self, ts):
        """起步闸门：三机是否都就绪（ADR-0014）。

  关闭闸门（`start_gate_on_task_state=false`）时恒真，行为与旧版逐值一致。
  开启时要求任务层处于 `GROUND_APPROACH`——该状态只会在
  `task_manager` 完成 `waitAirHover`（己方机已爬升到悬停高度）与 `release_control`
  （控制权已交给 trajectory_tracker）之后出现，因此等价于「三机就绪」。

  超时后记录等待原因。轨迹开始始终需要当前任务已进入 `GROUND_APPROACH`。
        """
        if getattr(self, 'validation_entities_', ''):
            if not self.armed_ or self.nav_state_ != OFFBOARD_NAV_STATE:
                return False
            if self.validation_entities_ == 'target':
                return True
            return (self.own_odom_rx_us_ is not None
                    and 0 <= ts - self.own_odom_rx_us_ < 1_000_000
                    and self.own_z_ >= self.gate_own_alt_m_ - self.gate_alt_tol_m_)
        if not self.gate_on_task_state_ or AgcTaskState is None:
            return True
        if self.gate_open_:
            return True
        if self.gate_t0_us_ is None:
            self.gate_t0_us_ = ts
            self.get_logger().info(
                f'起步闸门等待中：需 task_state={_TASK_GROUND_APPROACH} 且双方到巡航高度')
        waited = (ts - self.gate_t0_us_) * 1e-6

        # 判据 A：任务层已进入 GROUND_APPROACH（start 事务完成）。
        task_ok = self.task_state_ == _TASK_GROUND_APPROACH
        # 判据 B：双方都在各自巡航高度（`gate_own_alt_m_=0` 时不检查己方机）。
        own_ok = (self.gate_own_alt_m_ <= 0.0) or self.own_alt_ok_
        # 判据 C：目标机自身已爬到巡航高度（NED z 相对原点的上升量）。
        self_alt_ok = True
        if self.gate_own_alt_m_ > 0.0 and self.pos_ is not None and self.origins_ is not None:
            climbed = self.origins_[2] - self.pos_[2]      # NED 向下 ⇒ 上升 = 原点 − 当前
            self_alt_ok = climbed >= self.alt_m_ - self.gate_alt_tol_m_
        else:
            climbed = None

        if task_ok and own_ok and self_alt_ok:
            self.gate_open_ = True
            self.get_logger().info(
                f'起步闸门打开：task_state={self.task_state_} '
                f'己方机z={self.own_z_ if self.own_z_ is not None else float("nan"):.2f} '
                f'目标爬升={climbed if climbed is not None else float("nan"):.2f} m '
                f'→ 目标机进入 {self.motion_} 模式')
            return True

        if waited >= self.gate_timeout_s_:
            if not self.gate_warned_:
                self.gate_warned_ = True
                self.get_logger().error(
                    f'起步闸门等待 {waited:.1f}s：task_state={self.task_state_} '
                    f'own_alt_ok={own_ok} target_alt_ok={self_alt_ok}')
            return task_ok
        return False

    def _maybe_start(self, ts):
        """起点协议：起始位姿稳定持续 `start_dwell_s` **且三机就绪** → 记 episode t=0。"""
        if self.pos_ is None or self.speed_ is None:
            return
        if not self._gate_ready(ts):
            return
        sx, sy, sz = self._start_pose()
        d = math.sqrt((self.pos_[0] - sx) ** 2 + (self.pos_[1] - sy) ** 2 + (self.pos_[2] - sz) ** 2)
        if d <= self.start_tol_m_ and self.speed_ <= self.start_vel_eps_mps_:
            if self.stable_since_ is None:
                self.stable_since_ = ts
            elif (ts - self.stable_since_) * 1e-6 >= self.start_dwell_s_:
                self.t0_ = ts
                if getattr(self, 'validation_entities_', ''):
                    self.validation_epoch_pub_.publish(String(data=json.dumps({
                        'run_id': self.validation_run_id_, 'epoch': self.last_epoch_})))
                self.get_logger().info(f'episode t=0 (epoch={self.last_epoch_})')
        else:
            self.stable_since_ = None

    def _tick(self):
        if self.last_epoch_ is None:
            return  # 场景尚未完成首次位姿写入，等待提交后才发送 PX4 命令。
        # H0-回归：odom（或 episode 重锚后尚无 odom）未就绪时**不得静默 return**。
        # 病灶：`px4_1` 的 uXRCE session 比 `target_driver` 启动晚约 3 s，
        # driver 先收到 latched epoch → `origins_=None`，随后在上百拍内收不到 odom，
        # `_tick` 每拍静默返回 → 永不 ARM → 目标机停地面，任务 3 分钟后才以 AIR_SEARCH 超时暴露。
        # 更正：旧注释以"垂直差 14 m > 量程 12 m ⇒ 感知恒盲"为**诊断特征**；
        # 量程改 30.0 后 √(26.17²+14²)=29.68 m 仍在量程内（余量 0.32 m），该特征**已失效**。
        # 目标未起飞的判定**只能**靠下面的 `have_odom` 错误日志，不得依赖感知致盲。
        if not self.have_odom_ or self.origins_ is None:
            ts = self._now_us()
            tw = (ts - self.warmup_t0_) * 1e-6
            if tw >= self.odom_deadline_s_:
                if self.last_odom_warn_ is None or tw - self.last_odom_warn_ >= 5.0:
                    self.last_odom_warn_ = tw
                    self.get_logger().error(
                        f'[tw={tw:.1f}s] 无可用 odom（have_odom={self.have_odom_}, '
                        f'origins={"set" if self.origins_ is not None else "None"}）→ '
                        f'**未 ARM / 未起飞**。检查 `{self.ns_}` 的 uXRCE 会话与 '
                        f'`/fmu/out/vehicle_odometry` 是否有数据（本节点不会自行恢复）')
            return
        if self.link_lost_:
            return  # 链路中断授权生效：停发 Offboard → PX4 offboard-loss（非数据链失联；ADR-0010）
        ts = self._now_us()
        tw = (ts - self.warmup_t0_) * 1e-6     # 预热时间（**独立于** episode）

        # ① OffboardControlMode（位置）——切 OFFBOARD 前须持续流 > 1 s
        ocm = OffboardControlMode()
        ocm.timestamp = ts
        ocm.position = True
        self.pub_ocm_.publish(ocm)

        # ② 位置 setpoint：未进入 episode → 恒定悬停保持（不推进）；否则按 episode t 推进
        if self.t0_ is None:
            tgt = self._start_pose()
        else:
            tgt = self._apply_region(self._target((ts - self.t0_) * 1e-6))
        sp = TrajectorySetpoint()
        sp.timestamp = ts
        sp.position = [float(tgt[0]), float(tgt[1]), float(tgt[2])]
        # PX4 holds the current heading for NaN yaw. A fixed NED heading here
        # would demand a quarter turn from the standard spawn while lifting off.
        sp.yaw = math.nan if self.t0_ is None else 0.0
        self.pub_sp_.publish(sp)

        # ③ 起点协议：稳定判定 → episode t=0（未进入 episode 且已武装且未越界终止）
        if self.t0_ is None and self.episode_armed_ and not self.terminated_:
            self._maybe_start(ts)

        # ④ 预热（独立计时）→ arm + 切 OFFBOARD（失败则按 arm_retry_s_ 重试）
        if tw > 1.0 and not self.armed_:
            if self.last_arm_ is None or tw - self.last_arm_ > self.arm_retry_s_:
                self._send_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, p1=1.0)  # ARM
                self.last_arm_ = tw
                self.get_logger().warn(f'[tw={tw:.1f}s] requesting ARM (armed={self.armed_})')
        if self.armed_ and self.nav_state_ != OFFBOARD_NAV_STATE:
            if self.offboard_at_ is None or tw - self.offboard_at_ > self.arm_retry_s_:
                self._send_cmd(VehicleCommand.VEHICLE_CMD_SET_NAV_STATE, p1=float(OFFBOARD_NAV_STATE))
                self.offboard_at_ = tw
                self.get_logger().info(f'[tw={tw:.1f}s] requesting OFFBOARD (nav_state={self.nav_state_})')


def main():
    rclpy.init()
    node = IntruderDriver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
