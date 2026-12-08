"""路径消费：五类质量门 + 路径裁剪 + 前视参考点（G2 确定性占位消费者）。
身份（必须如实，见 ADR-0013）。 见 ADR-0013。
"""

import math

# 质量门拒绝原因（字符串常量，直接进日志/证据，勿随意改名）
NEVER_RECEIVED = 'never_received'
EMPTY = 'empty'
TOO_SHORT = 'too_short'
FRAME_MISMATCH = 'frame_mismatch'
STALE = 'stale'

REASON_TEXT = {
    NEVER_RECEIVED: '从未收到路径',
    EMPTY: '路径为空',
    TOO_SHORT: '路径位姿少于 2 个',
    FRAME_MISMATCH: '路径 frame_id 与期望帧不一致',
    STALE: '路径过期',
}

MIN_POSES = 2


class PathGateResult:
    """质量门判定结果（不可变，便于断言与日志）。"""

    __slots__ = ('ok', 'reason')

    def __init__(self, ok, reason=''):
        self.ok = bool(ok)
        self.reason = reason if not ok else ''

    def __eq__(self, other):
        if not isinstance(other, PathGateResult):
            return NotImplemented
        return self.ok == other.ok and self.reason == other.reason

    def __repr__(self):
        return 'PathGateResult(ok=%r, reason=%r)' % (self.ok, self.reason)


def _xy(pose_stamped):
    p = pose_stamped.pose.position
    return float(p.x), float(p.y)


def check_path_gate(path, expected_frame, age_s, max_age_s, ever_received):
    """五类质量门。返回 `PathGateResult`；`path` 为 `None` 表示当前无路径。

 参数
 ----
 path : nav_msgs/Path 或 None
 expected_frame : str，期望的顶层坐标系（本仓为 `agc_world`）
 age_s : float 或 None，源 stamp 与**仿真时钟当前值**之差（秒）；`None` = 无法计算
 max_age_s : float，有效期（秒）；`<= 0` 表示不做过期检查（显式关闭）
 ever_received : bool，启动后是否曾收到过路径
    """
    if path is None:
        return PathGateResult(False, NEVER_RECEIVED if not ever_received else STALE)

    poses = getattr(path, 'poses', None) or []
    if len(poses) == 0:
        return PathGateResult(False, EMPTY)
    if len(poses) < MIN_POSES:
        return PathGateResult(False, TOO_SHORT)

    frame = (getattr(path.header, 'frame_id', '') or '').strip()
    if frame != expected_frame:
        return PathGateResult(False, FRAME_MISMATCH)

    if max_age_s is not None and max_age_s > 0.0:
        # age_s 为 None（无法算）按过期处理：宁停不走。
        if age_s is None or age_s < 0.0 or age_s > max_age_s:
            return PathGateResult(False, STALE)

    return PathGateResult(True)


def _segment_lengths(points):
    out = []
    for i in range(1, len(points)):
        (x0, y0), (x1, y1) = points[i - 1], points[i]
        out.append(math.hypot(x1 - x0, y1 - y0))
    return out


def _cumulative(points):
    """各点到路径起点的累计弧长（长度与 points 一致，首项 0）。"""
    cum = [0.0]
    for seg in _segment_lengths(points):
        cum.append(cum[-1] + seg)
    return cum


def _interpolate(points, cum, s):
    """按弧长 `s` 在折线上线性插值出一个点；超出端点则夹到端点。"""
    if s <= 0.0:
        return points[0]
    if s >= cum[-1]:
        return points[-1]
    lo, hi = 0, len(cum) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if cum[mid] <= s:
            lo = mid
        else:
            hi = mid
    span = cum[hi] - cum[lo]
    if span <= 1e-12:
        return points[lo]
    t = (s - cum[lo]) / span
    (x0, y0), (x1, y1) = points[lo], points[hi]
    return (x0 + t * (x1 - x0), y0 + t * (y1 - y0))


def nearest_index(points, cum, robot_xy, search_dist):
    """在**起点起 search_dist 弧长窗口**内找离车最近的路径点索引。

 限界的意义：路径折返时，全路径线性扫会把"返程段"误判为更近，从而选到后段。
 返回 `(index, dist)`；`search_dist <= 0` 表示不限界。
    """
    limit = cum[-1] if search_dist is None or search_dist <= 0.0 else min(search_dist, cum[-1])
    rx, ry = robot_xy
    best_i, best_d = 0, float('inf')
    for i, (x, y) in enumerate(points):
        if cum[i] > limit:
            break
        d = math.hypot(x - rx, y - ry)
        if d < best_d:
            best_i, best_d = i, d
    return best_i, best_d


def _advance_index(points, cum, start_i, advance_m):
    """从 start_i 沿路径前进 advance_m 后落到的点索引（不越界）。"""
    target = cum[start_i] + max(0.0, advance_m)
    i = start_i
    while i + 1 < len(points) and cum[i] < target:
        i += 1
    return i


def tracking_reference(path, robot_xy, params):
    """由合格路径算出跟踪参考。

 返回 dict：
 * `point` —— 参考点 (x, y)（world 系）
 * `nearest` —— 限界最近的路径点 (x, y)
 * `nearest_idx`/`target_idx` —— 索引（便于日志）
 * `remaining_m`—— 参考点到路径末端的剩余弧长
 * `finished` —— 参考点是否已到路径末端且距末端小于 `goal_tol_m`

 `params` 键：
 * `search_dist_m` —— 最近点搜索窗口（弧长，`<=0` 不限界）
 * `lookahead_m` —— 前视弧长（"局部策略看多远"的唯一参数）
 * `goal_tol_m` —— 末端到位容差
    """
    points = [_xy(p) for p in path.poses]
    cum = _cumulative(points)
    search = float(params.get('search_dist_m', 0.0))
    lookahead = max(0.0, float(params.get('lookahead_m', 1.0)))
    goal_tol = max(0.0, float(params.get('goal_tol_m', 0.3)))

    near_i, near_d = nearest_index(points, cum, robot_xy, search)
    tgt_i = _advance_index(points, cum, near_i, lookahead)
    s = min(cum[near_i] + lookahead, cum[-1])
    point = _interpolate(points, cum, s)

    end = points[-1]
    remain = math.hypot(point[0] - end[0], point[1] - end[1])
    # 退化路径（所有点重合，total_arclength == 0）下 `_advance_index` 只能停在 index 0，
    # 但"参考点已在末端且车在容差内"仍成立 → 必须判 finished，否则到点后永不零速。
    # 判据用**参考点到末端 + 车到末端**双条件，与路径是否退化无关。
    car_to_end = math.hypot(robot_xy[0] - end[0], robot_xy[1] - end[1])
    finished = (remain <= goal_tol) and (car_to_end <= goal_tol)
    return {
        'point': point,
        'nearest': points[near_i],
        'nearest_idx': near_i,
        'nearest_dist_m': near_d,
        'target_idx': tgt_i,
        'remaining_m': remain,
        'finished': finished,
    }


def path_life_speed_limit(age_s, max_age_s, v_nominal, react_s, brake_accel, margin_m):
    """按**路径剩余寿命**反解本拍可执行的速度上界（`A − age` 是剩余寿命）。

 要求 `v·τ + v²/(2a) + margin ≤ A − age`，解得

     v_max_life = −aτ + √((aτ)² + 2a(A − age − margin))

 为什么需要它：`max_path_age_s` 是**上限**，不是"可以盲走这么久"。常规换路最晚在
 旧路年龄 `replan_period + plan_budget + handover` 附近才提交，若那时仍按 `v_max`
 跑，旧路会在车还在动的时候到期 —— 到期即零速，等于把「换路」变成「急停」。

 参数
 ----
 age_s : float 或 None，路径年龄（秒）；`None`（无法算）按**最保守**处理。
 max_age_s : float，寿命上限；`<= 0` 表示不启用（返回 `v_nominal`）。
 v_nominal : float，不限寿时的速度上界（通常是剖面 `v_ref` 或 `v_max`）。
 react_s / brake_accel / margin_m : 保守执行能力（`a` 取下界、`τ` 取实测 p95 加余量）。

 返回 float ≥ 0：`0` 表示剩余寿命已不足以在该裕量下停住，调用方须零速。
    """
    if max_age_s is None or max_age_s <= 0.0 or age_s is None or age_s < 0.0:
        return float(v_nominal)
    remaining = float(max_age_s) - float(age_s) - max(0.0, float(margin_m))
    if remaining <= 0.0:
        return 0.0
    a = max(float(brake_accel), 1e-6)
    tau = max(float(react_s), 0.0)
    v = -a * tau + math.sqrt((a * tau) ** 2 + 2.0 * a * remaining)
    return max(0.0, min(float(v_nominal), v))


def pilot_binding_ok(recv_rev, recv_pilot_xy, path, tol_m, approach_allow_m=0.0,
                     allow_detour=False):
    """路径是否仍绑定**接收时**那个领航点版本（不拿实时目标 XY 逐拍比对）。

 为什么不再拿实时 goal 比：移动目标每拍都在变，拿「路径末端 vs 当前目标」做一致性
 等于每拍都可能判不一致；路径刚发布就被拒绝，表现为周期性零速。

 绑定的是**接收时刻**的领航点（`rev` + 该版本的 XY），它在路径提交时已被规划器
 消费；此后目标再移动只影响下一次重规划，不影响这条路径的有效性。

 **判据本身不变**：仍走 `goal_consistent_with_path`，包括 `approach_allow_m > 0` 的
 「接近未到达」模式 —— 目标机在高空飞越障碍区时规划器只能给 `best_approach` 路径，
 其末端本就到不了领航点；把它判成不一致等于把接近模式整条废掉（实测 61 次零速）。

 返回 bool：`recv_rev` 为 None（旧发布者 / 未收到伴随信息）时退化为「无绑定」→ 放行。
    """
    if path is None or not getattr(path, 'poses', None):
        return False
    if recv_rev is None:
        return True
    if recv_pilot_xy is None:
        return True
    return goal_consistent_with_path(
        path, recv_pilot_xy, tol_m, approach_allow_m, allow_detour=allow_detour)


def frontier_detour_certified(cert, path, pilot_xy, goal_tol_m, min_disp_m=0.3):
    """校验规划器签发的未知目标前沿绕行证明是否与当前路径及领航点精确匹配。

    `cert` 为 `(path_stamp_ns, goal_x, goal_y)` 或 None；仅当三项全匹配且路径存在
    明确位移（>= `min_disp_m`）时放行，防止旧目标或退化零位移路径借道通过。
    """
    if cert is None or path is None or pilot_xy is None:
        return False
    poses = getattr(path, 'poses', None)
    if not poses or len(poses) < 2:
        return False
    stamp = getattr(getattr(path, 'header', None), 'stamp', None)
    if stamp is None:
        return False
    path_stamp_ns = int(stamp.sec) * 10**9 + int(stamp.nanosec)
    cert_stamp_ns, cert_gx, cert_gy = cert
    if path_stamp_ns <= 0 or path_stamp_ns != cert_stamp_ns:
        return False
    if math.hypot(cert_gx - pilot_xy[0], cert_gy - pilot_xy[1]) > max(0.0, float(goal_tol_m)):
        return False
    start = _xy(poses[0])
    end = _xy(poses[-1])
    return math.hypot(end[0] - start[0], end[1] - start[1]) >= max(0.0, float(min_disp_m))


def goal_consistent_with_path(path, goal_xy, tol_m, approach_allow_m=0.0, allow_detour=False):
    """路径末端是否**朝 goal 推进**（ADR-0013 修订，2026-11-18）。

 原判据是「末端距 goal ≤ tol_m」。它在"目标机在 12 m 高空飞越障碍区"时必然失败：
 目标正下方不可通行，规划器只能把车推到尽可能近的可通行节点（`kBestApproach`），
 末端永远到不了 goal ⇒ 被判 goal_mismatch ⇒ 零速 ⇒ 车原地冻结。

 修订后（`approach_allow_m > 0` 才启用，缺省 0 = **旧行为逐值不变**）：
  ① 末端距 goal ≤ `tol_m` → 一致（精确到达，原有语义）；
  ② 否则，若末端距 goal ≤ `approach_allow_m` **且**末端比起点更接近 goal → 一致
 （"接近但未到达"，且方向必须是对的）；
  ③ 若 `allow_detour=True`（由规划器按 `path_stamp_ns + goal_xy` 精确认证的未知目标
  绕障前沿路径）：允许末端暂时远离欧氏目标以绕出凹湾/宽障碍，但仍要求末端在
  `approach_allow_m` 内且路径有非零位移。

 ② 的第二个条件（比起点更近）是**防退化**：没有它，一条朝反方向走的路径只要末端
 偶然落在容差内就会被放行。它同时挡住"路径指向旧目标"——旧目标的末端不会比
 起点更接近**新**目标。

 参数
 ----
 approach_allow_m : float，接近模式的最大允许末端距离（m）；`<= 0` 关闭接近模式。

 不一致时**不得**继续跟踪该路径，也**不得**静默退回 goal-only——由调用方按零速处理。
    """
    if path is None or not getattr(path, 'poses', None):
        return False
    poses = path.poses
    end = _xy(poses[-1])
    d_end = math.hypot(end[0] - goal_xy[0], end[1] - goal_xy[1])
    if d_end <= max(0.0, float(tol_m)):
        return True
    allow = max(0.0, float(approach_allow_m))
    if allow <= 0.0 or d_end > allow:
        return False
    start = _xy(poses[0])
    if allow_detour:
        return math.hypot(end[0] - start[0], end[1] - start[1]) > 0.0
    d_start = math.hypot(start[0] - goal_xy[0], start[1] - goal_xy[1])
    return d_end < d_start


def straight_path_points(start_xy, goal_xy, spacing_m):
    """几何/直连占位的路径点生成（**仅用于台架/单测**；在线节点由发布方给路径）。

    直连 = 起点到目标的一条直线按 `spacing_m` 采样（含首尾）。不是 Navfn、不看 costmap。
    """
    sx, sy = start_xy
    gx, gy = goal_xy
    dist = math.hypot(gx - sx, gy - sy)
    step = max(1e-3, float(spacing_m))
    n = max(1, int(math.ceil(dist / step)))
    pts = []
    for i in range(n + 1):
        t = i / float(n)
        pts.append((sx + t * (gx - sx), sy + t * (gy - sy)))
    return pts
