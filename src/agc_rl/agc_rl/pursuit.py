"""路径跟踪：时间参数化前馈 + Samson 前馈-反馈律（纯逻辑，不依赖 ROS）。见 ADR-0056。
不规划、不避障、不发话题、不改 ABI、不倒车。
"""

import math

# 曲率趋零时的速度上限（避免除零；不是标定量）
_KAPPA_EPS = 1e-6


def _points(path):
    out = []
    for ps in path.poses:
        p = ps.pose.position
        out.append((float(p.x), float(p.y)))
    return out


def _wrap(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a <= -math.pi:
        a += 2.0 * math.pi
    return a


def _segments(points):
    """逐段弧长与段方向角。"""
    ds, theta = [], []
    for i in range(1, len(points)):
        (x0, y0), (x1, y1) = points[i - 1], points[i]
        seg = math.hypot(x1 - x0, y1 - y0)
        ds.append(seg)
        theta.append(math.atan2(y1 - y0, x1 - x0) if seg > 1e-9 else None)
    return ds, theta


def _curvature(points, ds):
    """逐点曲率 `κ[i] ≈ Δθ / Δs`（折线估计；端点用单侧差分）。"""
    n = len(points)
    if n < 2:
        return [0.0] * n
    _, theta = _segments(points)

    kappa = [0.0] * n
    prev = None
    for i in range(1, n):
        th = theta[i - 1]
        if th is None:
            continue
        if prev is not None and ds[i - 1] > 1e-9:
            kappa[i] = _wrap(th - prev) / ds[i - 1]
        prev = th
    if n >= 3:
        kappa[0] = kappa[1]
        kappa[-1] = kappa[-2]
    return kappa


def speed_profile(points, params):
    """逐点允许速度（m/s），按曲率 / 线加速度 / 角加速度约束传播。

    `params` 键：`v_max`、`w_max`、`a_acc`、`a_brake`、`a_lat`、`start_speed`。

    返回 `(profile, kappa)`。传播顺序：① 曲率与角速度限速 → ② 角加速度变化率限速
    → ③ 前向传播（加速能力）→ ④ 后向传播（制动能力）。
    """
    n = len(points)
    if n < 2:
        return [0.0] * n, [0.0] * n

    ds, _ = _segments(points)
    kappa = _curvature(points, ds)

    v_lim = [0.0] * n
    for i in range(n):
        kk = max(abs(kappa[i]), _KAPPA_EPS)
        v_lim[i] = min(params['v_max'],
                       math.sqrt(max(params['a_lat'], 0.0) / kk),
                       params['w_max'] / kk)
        if not math.isfinite(v_lim[i]) or v_lim[i] < 0.0:
            v_lim[i] = 0.0

    # ω = κ·v ⇒ dω/ds = (dκ/ds)·v ⇒ v ≤ sqrt(w_acc / |dκ/ds|)
    w_acc = max(params.get('w_acc', 2.0), 0.0)
    for i in range(1, n):
        if ds[i - 1] < 1e-9:
            continue
        dkds = abs(kappa[i] - kappa[i - 1]) / ds[i - 1]
        if dkds < 1e-9:
            continue
        v_wa = math.sqrt(w_acc / dkds)
        if math.isfinite(v_wa):
            v_lim[i] = min(v_lim[i], v_wa)
            v_lim[i - 1] = min(v_lim[i - 1], v_wa)

    # 前向传播：起点速度取**当前车速**，否则加速上限在整条路径上不生效
    fwd = list(v_lim)
    fwd[0] = min(v_lim[0], max(0.0, params.get('start_speed', 0.0)))
    for i in range(n - 1):
        reach = math.sqrt(fwd[i] * fwd[i] + 2.0 * max(params['a_acc'], 0.0) * ds[i])
        fwd[i + 1] = min(v_lim[i + 1], reach)

    # 后向传播：制动能力
    bwd = list(fwd)
    for i in range(n - 1, 0, -1):
        reach = math.sqrt(bwd[i] * bwd[i] + 2.0 * max(params['a_brake'], 0.0) * ds[i - 1])
        bwd[i - 1] = min(fwd[i - 1], reach)

    return bwd, kappa


def _project_onto_segment(points, cum, rx, ry, i_lo, i_hi):
    """在 `[i_lo, i_hi]` 的**线段**上投影车的位置，返回最近投影的 `(s, d, idx, tangent)`。

    投影到线段而不是最近离散点：离散点间距 0.25 m，取最近点会把纵向进度量化成
    台阶，`e_x` 随之跳变；线段投影给出连续的弧长进度。
    """
    best = None
    for j in range(i_lo, min(i_hi, len(points) - 2) + 1):
        (x0, y0), (x1, y1) = points[j], points[j + 1]
        dx, dy = x1 - x0, y1 - y0
        seg2 = dx * dx + dy * dy
        if seg2 <= 1e-18:
            continue
        t = ((rx - x0) * dx + (ry - y0) * dy) / seg2
        t = 0.0 if t < 0.0 else (1.0 if t > 1.0 else t)
        px, py = x0 + t * dx, y0 + t * dy
        d = math.hypot(px - rx, py - ry)
        if best is None or d < best[1]:
            s = cum[j] + t * math.sqrt(seg2)
            best = (s, d, j, math.atan2(dy, dx))
    return best


def reference(path, robot_xy, params, progress_s=None):
    """由路径算出跟踪参考（**带上次弧长进度**的线段投影）。

    `params` 键：`search_dist_m`（最近点搜索窗口，`<= 0` 不限界）、`robot_yaw`、
    `progress_s`（上次弧长进度，用于把搜索窗**从车后一段到车后 + 窗口**内锁定；
    也可直接作为 `params['progress_s']` 传入）、`lookahead_m`（纵向参考超前量），
    以及传给 `speed_profile` 的 `v_max` / `w_max` / `a_acc` / `a_brake` / `a_lat` / `start_speed`。

    返回 `None` = 路径不足两点。否则返回 dict：
    `point`、`s`（投影弧长）、`v_ref`、`w_ref`、`e_x`（沿路径纵向误差，前进为正）、
    `e_y`（左正横向误差）、`e_theta`（`tangent_yaw − robot_yaw` 归一）、`index`、`finished`。

    **为什么要进度**：早先只在 `[0, search_dist_m]` 里找最近点，车走出这个窗口后参考点
    会**留在车后**，`e_x` 变成大负数，`k_x` 项把车刹停。现在窗口以进度为中心，
    且 `e_x` 从**投影点沿路径推进**给出（`s_target − s_proj`），不再用「最近离散点」。
    """
    points = _points(path)
    if len(points) < 2:
        return None

    cum = [0.0]
    for i in range(1, len(points)):
        (x0, y0), (x1, y1) = points[i - 1], points[i]
        cum.append(cum[-1] + math.hypot(x1 - x0, y1 - y0))
    total = cum[-1]

    search = float(params.get('search_dist_m', 0.0) or 0.0)
    if progress_s is None:
        progress_s = params.get('progress_s')
    rx, ry = robot_xy

    # 搜索区间：有进度 → 以进度为中心 [s−back, s+fwd]（覆盖"车已在段中"与"换路后首拍"）；
    # 无进度 → 起点起 search 弧长（既有口径）。`search<=0` 且无进度 = 不限界。
    if progress_s is not None and search > 0.0:
        back = max(1.0, 0.5 * search)
        lo_s = max(0.0, float(progress_s) - back)
        hi_s = min(total, float(progress_s) + search)
    elif search > 0.0:
        lo_s, hi_s = 0.0, min(search, total)
    else:
        lo_s, hi_s = 0.0, total

    i_lo = 0
    while i_lo + 1 < len(points) and cum[i_lo + 1] <= lo_s:
        i_lo += 1
    i_hi = i_lo
    while i_hi + 1 < len(points) - 1 and cum[i_hi + 1] < hi_s:
        i_hi += 1

    proj = _project_onto_segment(points, cum, rx, ry, i_lo, i_hi)
    if proj is None:
        return None
    s_proj, _d, idx, tangent = proj

    profile, kappa = speed_profile(points, params)
    # 参考点 = 投影点沿路径**推进** `lookahead_m`（纵向目标），不取最近离散点。
    lookahead = max(0.0, float(params.get('lookahead_m', 0.0) or 0.0))
    s_ref = min(total, s_proj + lookahead)
    ref_xy = _point_at_arc(points, cum, s_ref)

    robot_yaw = params['robot_yaw']
    cos_r, sin_r = math.cos(robot_yaw), math.sin(robot_yaw)

    # 纵向误差：投影点相对车的**沿路径切向**分量（前进为正）。
    # 车在线上时它恒为 0 —— 这是有意的：差速车没有纵向自由度，`k_x` 只该在
    # 「车被挡在路径起点之前 / 已冲过路径终点」这类纵向真误差上起作用。
    # 早先它取「最近离散点 − 车」的纵向分量，车一走出 2 m 窗口该点就留在车后，
    # `e_x` 变成大负数 ⇒ `k_x` 把车刹停。现在窗口以**上次进度**为中心，该病根消除。
    px, py = _point_at_arc(points, cum, s_proj)
    dx, dy = px - rx, py - ry
    e_x = dx * math.cos(tangent) + dy * math.sin(tangent)
    # 横向误差：车体系横向分量（左正）。
    e_y = -sin_r * dx + cos_r * dy

    # 剖面取**参考点**（投影点 + 前视）的值：`profile[s_proj]` 是"此处允许速度"，
    # 静止起步时它恒为 0（`fwd[0] = start_speed`），拿它当 `v_ref` 会让车永远不动。
    # 前视点的剖面值才是"走到那里时可以达到的速度"，即前馈速度。
    i = min(range(len(points)), key=lambda k: abs(cum[k] - s_ref))
    # 剖面按**弧长插值**取值：点距 5 m 的粗采样路径上取最近顶点会把前视点错算成起点
    # （前视 1 m 落回 index 0 ⇒ `v_ref` 恒 0 ⇒ 车不动）。
    v_ref = _interp_scalar(cum, profile, s_ref)
    # 终点速度压到 0：剩余弧长不足制动距离时，剖面已由后向传播处理；
    # 这里再按 `remaining` 显式收口，避免末端靠惯性冲过路径终点。
    remaining = total - s_proj
    if remaining > 1e-9:
        a_brake = max(float(params.get('a_brake', 0.0) or 0.0), 1e-6)
        v_end = math.sqrt(2.0 * a_brake * remaining)
        v_ref = min(v_ref, v_end)
    else:
        v_ref = 0.0

    return {
        'point': ref_xy,
        's': s_proj,
        's_ref': s_ref,
        'tangent_yaw': tangent,
        'kappa': kappa[i],
        'v_ref': v_ref,
        'w_ref': kappa[i] * v_ref,
        'e_x': e_x,
        'e_y': e_y,
        'e_theta': _wrap(tangent - robot_yaw),
        'index': i,
        'finished': remaining <= 1e-9,
    }


def _point_at_arc(points, cum, s):
    """按弧长 `s` 在折线上插值出点；超出端点夹到端点。"""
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


def _interp_scalar(cum, values, s):
    """按弧长在标量序列上线性插值；超出端点夹到端点。"""
    if s <= cum[0]:
        return values[0]
    if s >= cum[-1]:
        return values[-1]
    lo, hi = 0, len(cum) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if cum[mid] <= s:
            lo = mid
        else:
            hi = mid
    span = cum[hi] - cum[lo]
    if span <= 1e-12:
        return values[lo]
    t = (s - cum[lo]) / span
    return values[lo] + t * (values[hi] - values[lo])


def _sinc(x):
    """`sin(x)/x`，x→0 取 1（跨轨项在 e_θ=0 处仍有增益）。"""
    if abs(x) < 1e-6:
        return 1.0
    return math.sin(x) / x


def tracking_command(ref, params, lateral_bias=0.0, *, settled=False):
    """Samson 前馈-反馈律：把参考与误差换成车体系 `(v, ω)`。

    `lateral_bias` 为动作层横向偏置（米，左正），与跨轨项同号叠加
    （正偏置 = 左 = 正 `angular.z`）。
    """
    e_theta = ref['e_theta']
    e_y = ref['e_y']
    e_x = ref.get('e_x', 0.0)

    v = ref['v_ref'] * math.cos(e_theta) + params['k_x'] * e_x
    v = min(max(v, 0.0), params['v_max'])

    # 静止重接路径时先缩小切向误差，避免带速转入当前车头的阻挡走廊。
    if settled and v > 0.0 and abs(e_theta) > params['reacquire_heading_rad']:
        w = params['k_theta'] * e_theta
        return 0.0, min(max(w, -params['w_max']), params['w_max'])

    w = (ref['w_ref']
         + params['k_theta'] * e_theta
         + params['k_y'] * ref['v_ref'] * _sinc(e_theta) * e_y
         + params['k_lateral'] * lateral_bias)
    w = min(max(w, -params['w_max']), params['w_max'])
    return v, w
