"""卡死检测与恢复 FSM（纯逻辑，无 ROS 依赖；ROS 适配留在命令源）。见 ADR-0054。

本模块只判定与给出动作意图：不写任务状态、不发第二路速度；时间由调用方注入（仿真秒）。
"""

# ---- 状态（诊断里的稳定字符串，可直接被日志/录屏证据引用；勿随意改名）----
NORMAL = 'NORMAL'
SUSPECTED = 'SUSPECTED'
RECOVER_REPLAN = 'RECOVER_REPLAN'
RECOVER_ALIGN = 'RECOVER_ALIGN'
VERIFY = 'VERIFY'
COOLDOWN = 'COOLDOWN'
FAILED_STOP = 'FAILED_STOP'

# ---- 归因（同一状态的可解释分类；是证据字段，不是命令语义）----
CLS_INPUT_INVALID = 'input_invalid'
CLS_AT_GOAL = 'at_goal'
CLS_PATH_END = 'path_end'
CLS_SAFETY_STOP = 'safety_stop'
CLS_NO_PROGRESS = 'no_progress'
CLS_TRACKING_MISMATCH = 'tracking_mismatch'
CLS_RECOVERED = 'recovered'
CLS_BUDGET_EXHAUSTED = 'budget_exhausted'
CLS_IDLE = 'idle'
CLS_RECOVERING = 'recovering'

# ---- 动作意图（命令源据此换算成既有 cmd_vel_raw；本模块不发布任何话题）----
ACTION_TRACK = 'track'      # 正常跟踪（命令源自己的策略输出）
ACTION_STOP = 'stop'        # 零速
ACTION_REPLAN = 'replan'    # 零速 + 一次当前位姿重算请求（非命令型请求话题）
ACTION_ALIGN = 'align'      # 受限原地对准：v=0、w=align_w；安全层可裁剪

# 安全层里「输入/地图上游断流」导致的零速档位：此时应等待上游恢复，不得计为几何卡死或锁存 FAILED_STOP。
_SAFETY_INPUT_OUTAGE = frozenset((
    'STARTUP', 'NO_COMMAND', 'NO_PERMIT', 'BODY_INVALID', 'MAP_MISSING',
    'MAP_STALE', 'MAP_INVALID', 'CLOCK_ANOMALY', 'PARAM_INVALID',
    'BUDGET_EXCEEDED'))

# 安全层里「几何障碍拦停」导致的零速档位：按安全拦停归因，恢复通行（PASS/SLOW）时可释放因安全拦停产生的锁存。
_SAFETY_OBSTACLE_STOP = frozenset(('STOP_EMERGENCY', 'STOP_COLLISION'))

# 安全层里「本拍不驱动车体」的档位（与 `safety_policy.hpp` 的 toString 同字面）。
_SAFETY_NON_DRIVING = _SAFETY_INPUT_OUTAGE | _SAFETY_OBSTACLE_STOP


class RecoveryParams:
    """可标定量；全部由 `rl.yaml` 的 `recovery.*` 单一注入。"""

    __slots__ = (
        'window_s', 'progress_translation_m', 'progress_rotation_rad',
        'cmd_v_eps', 'cmd_w_eps', 'replan_wait_s', 'align_enabled',
        'align_max_rad', 'align_yaw_rate_max', 'align_timeout_s',
        'align_deadband_rad', 'decay_speed_mps', 'verify_s', 'cooldown_s',
        'max_attempts', 'total_budget_s', 'path_end_replan_s', 'yaw_flip_rad')

    def __init__(self, **kw):
        d = dict(
            window_s=4.0,
            progress_translation_m=0.10,
            progress_rotation_rad=0.15,
            cmd_v_eps=0.05,
            cmd_w_eps=0.10,
            replan_wait_s=2.0,
            align_enabled=False,
            align_max_rad=0.6,
            align_yaw_rate_max=0.4,
            align_timeout_s=2.5,
            align_deadband_rad=0.15,
            decay_speed_mps=0.08,
            verify_s=2.0,
            cooldown_s=1.0,
            max_attempts=2,
            total_budget_s=20.0,
            path_end_replan_s=2.0,
            yaw_flip_rad=0.05,
        )
        for k, v in d.items():
            setattr(self, k, kw.pop(k, v))
        if kw:
            raise TypeError('未知恢复参数：%s' % sorted(kw))
        if self.window_s <= 0.0:
            raise ValueError('recovery.window_s 必须 > 0')
        if self.max_attempts < 1:
            raise ValueError('recovery.max_attempts 必须 >= 1')


class RecoveryInput:
    """一拍输入（全部为调用方已核验过的事实；本模块不自行读 ROS 状态）。"""

    __slots__ = (
        'now_s', 'authorized', 'inputs_trusted', 'at_goal', 'path_end',
        'cmd_v', 'cmd_w', 'odom_xy', 'odom_yaw', 'body_speed_mps',
        'safety_state', 'heading_err', 'path_id', 'episode_changed',
        'degraded_perception')

    def __init__(self, **kw):
        d = dict(
            now_s=None, authorized=False, inputs_trusted=False, at_goal=False,
            path_end=False, cmd_v=0.0, cmd_w=0.0, odom_xy=(0.0, 0.0),
            odom_yaw=0.0, body_speed_mps=0.0, safety_state=None,
            heading_err=0.0, path_id='', episode_changed=False,
            degraded_perception=False)
        for k, v in d.items():
            setattr(self, k, kw.pop(k, v))
        if kw:
            raise TypeError('未知恢复输入：%s' % sorted(kw))


class RecoveryDecision:
    """一拍输出：状态 + 归因 + 动作意图 + 事件计数（全部进诊断 JSON）。"""

    __slots__ = (
        'state', 'classification', 'action', 'align_w', 'replan_request',
        'attempts', 'max_attempts', 'replan_requests', 'stalled_s',
        'progress_m', 'progress_rad', 'event_elapsed_s', 'budget_left_s',
        'latched', 'safety_stop', 'reason', 'events_total', 'events_recovered',
        'events_failed', 'path_id')

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))

    def as_dict(self):
        return {k: getattr(self, k) for k in self.__slots__}


def _wrap_pi(a):
    while a > 3.141592653589793:
        a -= 6.283185307179586
    while a < -3.141592653589793:
        a += 6.283185307179586
    return a


def _sign(v):
    return 1.0 if v >= 0.0 else -1.0


class RecoveryFsm:
    """状态机本体。确定性：同样的输入序列给出同样的状态与计数（可单测、可回放）。"""

    def __init__(self, params, *, safety_enforce=True):
        self.params = params
        self._safety_enforce = safety_enforce
        self.reset()

    # ------------------------------------------------------------ 生命周期
    def reset(self):
        """冷复位（启动 / 新 episode / 授权丢失）：清事件、清锁存、清窗口。"""
        self._state = NORMAL
        self._cls = CLS_IDLE
        self._event_start_s = None
        self._attempts = 0
        self._replan_requests = 0
        self._replan_deadline_s = None
        self._replan_path_id = ''
        self._align_start_yaw = 0.0
        self._align_start_s = None
        self._align_w = 0.0
        self._verify_deadline_s = None
        self._cooldown_until_s = None
        self._latched = False
        self._latched_degraded = False
        self._latched_safety_stop = False
        self._event_had_safety_stop = False
        self._win_start_s = None
        self._win_xy = None
        self._win_yaw = 0.0
        self._prev_xy = None
        self._prev_yaw = None
        self._acc_rot = 0.0
        self._net_yaw_start = 0.0
        self._yaw_flips = 0
        self._last_yaw_step = 0.0
        self._flip_times = []
        self._events_total = 0
        self._events_recovered = 0
        self._events_failed = 0
        self._path_end_since_s = None
        self._path_end_path_id = ''
        self._path_end_requests = 0
        self._path_end_next_s = None
        self._last_decision = None

    def _reset_event(self):
        self._state = NORMAL
        self._event_start_s = None
        self._attempts = 0
        self._replan_requests = 0
        self._replan_deadline_s = None
        self._align_start_s = None
        self._align_w = 0.0
        self._verify_deadline_s = None
        self._cooldown_until_s = None
        self._latched = False
        self._latched_degraded = False
        self._latched_safety_stop = False
        self._event_had_safety_stop = False
        self._win_start_s = None
        self._win_xy = None
        self._prev_xy = None
        self._prev_yaw = None
        self._acc_rot = 0.0
        self._yaw_flips = 0
        self._last_yaw_step = 0.0
        self._flip_times = []

    # ------------------------------------------------------------ 观测换算
    def _sample(self, inp):
        """记录本拍里程计样本，返回窗口内的（净平移, 累计转角, 净转角）。"""
        xy = (float(inp.odom_xy[0]), float(inp.odom_xy[1]))
        yaw = float(inp.odom_yaw)
        if self._win_start_s is None or self._win_xy is None or self._prev_xy is None:
            self._win_start_s = inp.now_s
            self._win_xy = xy
            self._win_yaw = yaw
            self._net_yaw_start = yaw
            self._prev_xy = xy
            self._prev_yaw = yaw
            self._acc_rot = 0.0
            self._yaw_flips = 0
            self._last_yaw_step = 0.0
            return 0.0, 0.0, 0.0
        dyaw = _wrap_pi(yaw - self._prev_yaw)
        self._acc_rot += abs(dyaw)
        if abs(dyaw) >= self.params.yaw_flip_rad:
            if self._last_yaw_step != 0.0 and _sign(dyaw) != _sign(self._last_yaw_step):
                self._yaw_flips += 1
                self._flip_times.append(float(inp.now_s))
            self._last_yaw_step = dyaw
        cutoff = float(inp.now_s) - self.params.window_s
        while self._flip_times and self._flip_times[0] < cutoff:
            self._flip_times.pop(0)
        self._prev_xy = xy
        self._prev_yaw = yaw
        net_m = ((xy[0] - self._win_xy[0]) ** 2 + (xy[1] - self._win_xy[1]) ** 2) ** 0.5
        net_rot = _wrap_pi(yaw - self._net_yaw_start)
        return net_m, self._acc_rot, net_rot

    def _progressed(self, net_m, acc_rot, net_rot, elapsed_s):
        p = self.params
        if net_m >= p.progress_translation_m:
            return True
        # 转角进展必须在**足够长的窗口**里成立：一拍之内从 +0.6 摆到 −0.6 也是
        # `|净转角| == 累计转角`，但那是换向，不是推进（B1 表「来回旋转」）。
        if elapsed_s < 0.5 * p.window_s:
            return False
        # 原地转向独立判：累计转角够大、净转角也够，且**方向一致**
        # （|净转角| / 累计转角 过半）——原地来回摆动不得算进展。
        return (acc_rot >= p.progress_rotation_rad
                and abs(net_rot) >= 0.5 * p.progress_rotation_rad
                and abs(net_rot) >= 0.5 * acc_rot)

    def _want_motion(self, inp):
        p = self.params
        return abs(float(inp.cmd_v)) >= p.cmd_v_eps or abs(float(inp.cmd_w)) >= p.cmd_w_eps

    def _safety_non_driving(self, inp):
        return self._safety_enforce and inp.safety_state in _SAFETY_NON_DRIVING

    def _safety_input_outage(self, inp):
        return self._safety_enforce and inp.safety_state in _SAFETY_INPUT_OUTAGE

    def _safety_obstacle_stop(self, inp):
        return self._safety_enforce and inp.safety_state in _SAFETY_OBSTACLE_STOP

    def _alignment_allowed(self, inp):
        """执行模式下由 PASS/SLOW 授权对准，观察模式无此门控。"""
        return not self._safety_enforce or inp.safety_state in ('PASS', 'SLOW')

    def _stall_s(self, inp):
        if self._win_start_s is None:
            return 0.0
        return max(0.0, float(inp.now_s) - self._win_start_s)

    def _budget_left(self, inp):
        if self._event_start_s is None:
            return float(self.params.total_budget_s)
        return max(0.0, self.params.total_budget_s - (float(inp.now_s) - self._event_start_s))

    def _enter_failed(self, inp, cls):
        if not self._latched:
            self._events_failed += 1
        self._latched = True
        self._latched_degraded = bool(inp.degraded_perception)
        self._latched_safety_stop = bool(
            self._safety_obstacle_stop(inp)
            or self._event_had_safety_stop
            or self._cls == CLS_SAFETY_STOP
            or cls == CLS_SAFETY_STOP
        )
        self._state = FAILED_STOP
        self._cls = cls
        self._align_w = 0.0
        self._replan_deadline_s = None
        self._verify_deadline_s = None
        self._cooldown_until_s = None

    def clear_degraded_latch(self):
        """感知恢复 FULL 时释放降级期间触发的 FAILED_STOP 锁存（ADR-0064）。"""
        if self._state == FAILED_STOP and self._latched_degraded:
            self._reset_event()
            self._cls = CLS_RECOVERED
            return True
        return False

    def clear_safety_stop_latch(self):
        """安全层从几何障碍拦停恢复 PASS/SLOW 时释放安全拦停锁存（动态障碍让行恢复）。"""
        if self._state == FAILED_STOP and self._latched_safety_stop:
            self._reset_event()
            self._cls = CLS_RECOVERED
            return True
        return False

    def _start_event(self, inp, cls):
        if self._event_start_s is None:
            self._events_total += 1
            self._event_start_s = float(inp.now_s)
        if cls == CLS_SAFETY_STOP or self._safety_obstacle_stop(inp):
            self._event_had_safety_stop = True
        self._state = SUSPECTED
        self._cls = cls

    def _decision(self, inp, action, cls=None, reason=''):
        net_m, acc_rot, _ = 0.0, self._acc_rot, 0.0
        if self._win_xy is not None and inp.odom_xy is not None:
            net_m = ((float(inp.odom_xy[0]) - self._win_xy[0]) ** 2
                     + (float(inp.odom_xy[1]) - self._win_xy[1]) ** 2) ** 0.5
        d = RecoveryDecision(
            state=self._state,
            classification=self._cls if cls is None else cls,
            action=action,
            align_w=self._align_w if action == ACTION_ALIGN else 0.0,
            replan_request=False,
            attempts=self._attempts,
            max_attempts=self.params.max_attempts,
            replan_requests=self._replan_requests,
            stalled_s=self._stall_s(inp),
            progress_m=round(net_m, 4),
            progress_rad=round(acc_rot, 4),
            event_elapsed_s=(0.0 if self._event_start_s is None
                             else round(float(inp.now_s) - self._event_start_s, 3)),
            budget_left_s=round(self._budget_left(inp), 3) if inp.now_s is not None else None,
            latched=self._latched,
            safety_stop=bool(self._safety_non_driving(inp)),
            reason=reason,
            events_total=self._events_total,
            events_recovered=self._events_recovered,
            events_failed=self._events_failed,
            path_id=str(inp.path_id),
        )
        self._last_decision = d
        return d

    def _request_replan(self, inp):
        self._replan_requests += 1
        self._replan_deadline_s = float(inp.now_s) + self.params.replan_wait_s
        self._replan_path_id = str(inp.path_id)
        # 请求之后重新起一个观测窗口：验证「请求是否带来实际推进」。
        self._win_start_s = float(inp.now_s)
        self._win_xy = (float(inp.odom_xy[0]), float(inp.odom_xy[1]))
        self._prev_xy = self._win_xy
        self._prev_yaw = float(inp.odom_yaw)
        self._win_yaw = float(inp.odom_yaw)
        self._net_yaw_start = float(inp.odom_yaw)
        self._acc_rot = 0.0
        self._yaw_flips = 0
        self._last_yaw_step = 0.0

    # ------------------------------------------------------------ 主循环
    def step(self, inp):
        p = self.params

        # ① 时钟不可用：不推进任何阶段，零速（调用方本就会零速）。
        if inp.now_s is None:
            self._cls = CLS_INPUT_INVALID
            return self._decision(inp, ACTION_STOP, reason='no_clock')

        # ② 授权丢失 / episode 切换：清锁存与全部恢复动作。
        if inp.episode_changed or not inp.authorized:
            self.reset()
            self._cls = CLS_INPUT_INVALID
            return self._decision(inp, ACTION_STOP, reason='input_invalid')

        # ③ 其余输入不可信：保状态、不推进（锁存不被瞬时断流清除）。
        # 尚未进入恢复动作（NORMAL/COOLDOWN/SUSPECTED）时，输入不可信期间车体不被允许驱动，
        # 必须清零卡死计时窗，避免输入恢复后首拍即把断流等待时长误算作 no_progress。
        if not inp.inputs_trusted:
            if self._state == FAILED_STOP:
                self._cls = CLS_INPUT_INVALID
                return self._decision(inp, ACTION_STOP, reason='input_invalid')
            if self._state in (NORMAL, COOLDOWN, SUSPECTED):
                self._reset_event()
            self._cls = CLS_INPUT_INVALID
            return self._decision(inp, ACTION_STOP, reason='input_invalid')

        # ③' 安全层因上游输入/地图断流或超龄保持零速（MAP_STALE/MAP_MISSING 等）：
        # 规划器此时同样无新鲜地图可重算，不得消耗恢复预算或锁存 FAILED_STOP；
        # 若此前已因其他故障锁存则保持锁存，否则暂停卡死计时等待上游恢复。
        if self._safety_input_outage(inp):
            if self._state == FAILED_STOP:
                return self._decision(inp, ACTION_STOP, reason='latched')
            self._reset_event()
            self._cls = CLS_INPUT_INVALID
            return self._decision(inp, ACTION_STOP, reason='safety_input_outage')

        # ④ 已到真实目标：正常停车，不计卡死。
        if inp.at_goal:
            self._reset_event()
            self._cls = CLS_AT_GOAL
            return self._decision(inp, ACTION_STOP, reason='at_goal')

        net_m, acc_rot, net_rot = self._sample(inp)
        # 跟踪失配：窗口内反复换向 + 航向误差大 + 没有平移 → 旋转不能算"进展"，
        # 否则"原地来回摆"会被自己的转角骗过。优先修参考/重算（B1 表）。
        flips = len(self._flip_times)
        flip_span = (float(inp.now_s) - self._flip_times[0]) if flips else 0.0
        mismatch = (flips >= 4 and flip_span >= 0.5 * p.window_s
                    and abs(float(inp.heading_err)) > 0.5
                    and net_m < p.progress_translation_m)
        # 对准动作期间转动是**预期行为**，不由"进展"判定结束；只由角上限/超时结束。
        elapsed_win = (0.0 if self._win_start_s is None
                       else float(inp.now_s) - self._win_start_s)
        if self._state == RECOVER_REPLAN:
            # 重算之后的"恢复"只认**平移**推进：换了路径但车仍在原地不算恢复。
            progressed = net_m >= p.progress_translation_m
        else:
            progressed = (self._state != RECOVER_ALIGN and not mismatch
                          and self._progressed(net_m, acc_rot, net_rot, elapsed_win))

        # ⑤ 部分路径末端：等待新路/重算，不算卡死，也不锁存。
        if inp.path_end and self._state in (NORMAL, COOLDOWN):
            self._cls = CLS_PATH_END
            if self._path_end_path_id != str(inp.path_id):
                self._path_end_path_id = str(inp.path_id)
                self._path_end_since_s = float(inp.now_s)
                self._path_end_requests = 0
                self._path_end_next_s = float(inp.now_s) + p.path_end_replan_s
            if (self._path_end_next_s is not None
                    and float(inp.now_s) >= self._path_end_next_s
                    and self._path_end_requests < p.max_attempts):
                self._path_end_requests += 1
                self._replan_requests += 1
                self._path_end_next_s = float(inp.now_s) + p.path_end_replan_s
                d = self._decision(inp, ACTION_REPLAN, reason='path_end')
                d.replan_request = True
                return d
            return self._decision(inp, ACTION_STOP, reason='path_end')
        else:
            self._path_end_since_s = None
            self._path_end_path_id = ''
            self._path_end_next_s = None

        # ⑥ 锁存后的行为：零速，直到授权/终态清除（有界：不再尝试动作）。
        # 若锁存源于几何安全拦停且安全层此时已恢复通行（PASS/SLOW），自动释放锁存，
        # 避免 G2 路径短时过期期间错失 STOP_COLLISION→PASS 边沿回调导致永久死锁。
        if self._state == FAILED_STOP:
            if self._latched_safety_stop and self._alignment_allowed(inp):
                self.clear_safety_stop_latch()
            else:
                return self._decision(inp, ACTION_STOP, reason='latched')

        # ⑦ 正常进展：回到 NORMAL（含从恢复动作中恢复）。
        if progressed:
            if self._state in (RECOVER_REPLAN, RECOVER_ALIGN, VERIFY):
                self._events_recovered += 1
                self._state = COOLDOWN
                self._cls = CLS_RECOVERED
                self._cooldown_until_s = float(inp.now_s) + p.cooldown_s
                self._align_w = 0.0
                self._replan_deadline_s = None
                self._verify_deadline_s = None
                # 事件成功收尾：本次事件预算与尝试次数不再跨事件累计。
                self._event_start_s = None
                self._attempts = 0
                return self._decision(inp, ACTION_TRACK, reason='recovered')
            # `SUSPECTED`（还没发动作）与 `NORMAL`：只是按时推进，不是"恢复成功"。
            self._reset_event()
            self._cls = CLS_IDLE
            return self._decision(inp, ACTION_TRACK, reason='')

        # ⑧ 策略本身要求零速：不是卡死，重新起窗口。
        if not self._want_motion(inp):
            if self._state in (NORMAL, COOLDOWN):
                self._reset_event()
                self._cls = CLS_IDLE
                return self._decision(inp, ACTION_TRACK, reason='idle')
            # 恢复动作期间策略要求零速：放弃动作、回到正常跟踪。
            self._reset_event()
            self._cls = CLS_IDLE
            return self._decision(inp, ACTION_TRACK, reason='idle')

        safety_stop = self._safety_non_driving(inp)
        if self._state in (SUSPECTED, RECOVER_REPLAN, RECOVER_ALIGN, VERIFY) and self._safety_obstacle_stop(inp):
            self._event_had_safety_stop = True
        stalled = self._stall_s(inp) >= p.window_s

        # ⑨ 状态推进。
        if self._state in (NORMAL, COOLDOWN):
            if not stalled:
                self._cls = CLS_SAFETY_STOP if safety_stop else CLS_IDLE
                return self._decision(inp, ACTION_TRACK, reason='')
            if safety_stop:
                self._start_event(inp, CLS_SAFETY_STOP)
            elif mismatch:
                self._start_event(inp, CLS_TRACKING_MISMATCH)
            else:
                self._start_event(inp, CLS_NO_PROGRESS)
            return self._decision(inp, ACTION_STOP, reason='suspected')

        # ⑥' 跟踪失配不必等满窗口：换向次数已经证明了"在原地来回"。
        if mismatch and self._state in (NORMAL, COOLDOWN):
            self._start_event(inp, CLS_TRACKING_MISMATCH)
            return self._decision(inp, ACTION_STOP, reason='suspected')

        if self._state == SUSPECTED:
            # 挂起一拍后进入第一次恢复动作（便于诊断看到两阶段）。
            return self._begin_replan(inp)

        if self._state == RECOVER_REPLAN:
            if self._budget_left(inp) <= 0.0:
                self._enter_failed(inp, CLS_BUDGET_EXHAUSTED)
                return self._decision(inp, ACTION_STOP, reason='budget')
            # 新版本路径到达 → 进入验证期（真正推进才算恢复成功）。
            if str(inp.path_id) != self._replan_path_id:
                self._state = VERIFY
                self._cls = CLS_RECOVERING
                self._verify_deadline_s = float(inp.now_s) + p.verify_s
                return self._decision(inp, ACTION_TRACK, reason='new_path')
            if float(inp.now_s) >= (self._replan_deadline_s or 0.0):
                return self._escalate(inp)
            return self._decision(inp, ACTION_STOP, reason='replan_wait')

        if self._state == RECOVER_ALIGN:
            return self._step_align(inp)

        if self._state == VERIFY:
            if self._budget_left(inp) <= 0.0:
                self._enter_failed(inp, CLS_BUDGET_EXHAUSTED)
                return self._decision(inp, ACTION_STOP, reason='budget')
            if float(inp.now_s) >= (self._verify_deadline_s or 0.0):
                if self._attempts >= p.max_attempts:
                    self._enter_failed(inp, CLS_BUDGET_EXHAUSTED)
                    return self._decision(inp, ACTION_STOP, reason='no_verify')
                return self._begin_replan(inp)
            return self._decision(inp, ACTION_TRACK, reason='verify')

        # 兜底：未知状态不得静默继续（安全侧取零速）。
        self._reset_event()
        self._cls = CLS_IDLE
        return self._decision(inp, ACTION_TRACK, reason='')

    # ------------------------------------------------------------ 动作入口
    def _begin_replan(self, inp):
        self._attempts += 1
        self._state = RECOVER_REPLAN
        if self._safety_obstacle_stop(inp):
            self._event_had_safety_stop = True
            self._cls = CLS_SAFETY_STOP
        elif self._cls not in (CLS_SAFETY_STOP, CLS_TRACKING_MISMATCH, CLS_NO_PROGRESS):
            self._cls = CLS_SAFETY_STOP if self._event_had_safety_stop else CLS_NO_PROGRESS
        self._request_replan(inp)
        d = self._decision(inp, ACTION_REPLAN, reason='replan')
        d.replan_request = True
        return d

    def _escalate(self, inp):
        """重算等待期满仍未推进：考虑一次受限原地对准，否则失败锁存。"""
        p = self.params
        if (p.align_enabled and self._alignment_allowed(inp)
                and abs(float(inp.heading_err)) >= p.align_deadband_rad
                and self._attempts < p.max_attempts):
            self._attempts += 1
            self._state = RECOVER_ALIGN
            self._cls = CLS_RECOVERING
            self._align_start_s = float(inp.now_s)
            self._align_start_yaw = float(inp.odom_yaw)
            self._align_w = 0.0
            return self._decision(inp, ACTION_STOP, reason='align_wait_decay')
        self._enter_failed(inp, CLS_BUDGET_EXHAUSTED)
        return self._decision(inp, ACTION_STOP, reason='exhausted')

    def _step_align(self, inp):
        p = self.params
        now = float(inp.now_s)
        # 执行模式下，安全层未证明允许运动（含未知/过期）即结束尝试。
        if not self._alignment_allowed(inp):
            self._enter_failed(inp, CLS_SAFETY_STOP)
            return self._decision(inp, ACTION_STOP, reason='safety_reject')
        # 先等已有速度衰减，再开始转动。
        if abs(float(inp.body_speed_mps)) > p.decay_speed_mps:
            return self._decision(inp, ACTION_STOP, reason='decay')
        rotated = abs(_wrap_pi(float(inp.odom_yaw) - self._align_start_yaw))
        timed_out = now - (self._align_start_s or now) >= p.align_timeout_s
        if rotated >= p.align_max_rad or timed_out:
            self._align_w = 0.0
            self._state = VERIFY
            self._cls = CLS_RECOVERING
            self._verify_deadline_s = now + p.verify_s
            return self._decision(inp, ACTION_TRACK, reason='align_done')
        # 方向由**航向误差符号**定（朝参考点转），速度由配置上限定，总角由 align_max_rad 界住。
        self._align_w = _sign(float(inp.heading_err)) * p.align_yaw_rate_max
        return self._decision(inp, ACTION_ALIGN, reason='align')

    # ------------------------------------------------------------ 观测
    def applicable(self, inp):
        """辅助：诊断用——本拍是否会被 FSM 判为「可能卡死」（不计入状态）。"""
        return self._want_motion(inp) and not self._safety_non_driving(inp)
