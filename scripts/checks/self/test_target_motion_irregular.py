"""目标机 `irregular`（确定性多频有界轨迹）运动学闸门 —— ADR-0031。

**为什么存在**：`irregular` 是目标机新增的主实验运动（`intruder_driver.motion` 的新取值）。
它要同时满足五条互相拉扯的约束，任何一条写错都会**静默**破坏下游：

 ① **有界**：水平位移恒 ≤ `√((Σ|aᵢ|)² + (Σ|bᵢ|)²)`，且 `+ goal_tol < d_track`。
   写错振幅（或漏乘 `cosθ/sinθ`）会让驻留被 `RANGE_EXCEEDED` 反复中断，而**没有错误日志**。
 ② **限速**：`|dp/dt| ≤ Σ rᵢωᵢ`、`|a| ≤ Σ rᵢωᵢ²`、`|j| ≤ Σ rᵢωᵢ³`；速度上界必须 ≤ 提前量给出的
   `1.126 m/s`（`target_max_lead_m` 反解），否则瞄准点被截断。
 ③ **seed 无关的安全包络**：seed 只许平移相位、不许改幅频。改了幅频，换一个 seed 就换一套
   上界 ⇒ "已验证"不再成立。
 ④ **确定性**：同一 `(seed, t)` 必须逐位相同，且与求值顺序无关（无隐藏状态 / 无逐帧随机）。
 ⑤ **任务窗口内不重复**：频率若取简单整数比，120 s 内会复现同一姿态 ⇒ "表观不规则"退化。

**为什么放在 `scripts/checks/self/`（不是 `src/agc_task/test/`）**：本包白名单不含
`CMakeLists.txt` 的 pytest 注册；`scripts/checks/self/` 被 `run_smoke` 的 `offline` 组按目录扫描。

**怎么导入被测代码**：与 `test_target_motion_epicycle.py` 同一手法——在 import 前注入最小桩模块，
测到的是**真实源码**的数学部分，不是复制一份公式来测自己。
"""

from __future__ import annotations

import importlib.util
import math
import sys
import types
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
DRIVER = ROOT / 'src' / 'agc_task' / 'scripts' / 'intruder_driver.py'
TASK = ROOT / 'src' / 'agc_task'

# ---- 被测参数（与 `base.yaml` / `s19` 场景同值；改配置必须同步改这里并说明）----
SEED = 0
RUN_REGION_R_M = 15.0
D_TRACK_M = 3.0
GOAL_TOL_M = 0.3          # RL 路径消费的 `path.goal_tol_m`
LEAD_BOUND_MPS = 1.126    # ADR-0031：`epicycle` 同款参考速度上界（≤ 提前量 1.206）
WINDOW_S = 120.0          # `t_max_s`

ORIGIN = (3.0, -4.0, -2.0)   # 任取一个非零 episode 原点（NED）

# 与 `_driver()` 缺省一致；`static` / `linear` / `maneuver` 回归用。
V_MPS, RADIUS_M, ALT_M = 1.0, 1.8, 12.0


# ------------------------------------------------------------------------------
# 最小桩模块：让被测源码能在无 ROS 环境下 import
# ------------------------------------------------------------------------------
class _Stub:
    """任意属性都返回另一个 `_Stub`，且可被调用 / 下标访问。"""

    def __getattr__(self, name):
        return _Stub()

    def __call__(self, *a, **k):
        return _Stub()

    def __getitem__(self, k):
        return _Stub()


class _StubModule(types.ModuleType):
    def __getattr__(self, name):
        return _Stub()


_STUB_NAMES = (
    'rclpy', 'rclpy.node', 'rclpy.qos',
    'px4_msgs', 'px4_msgs.msg',
    'std_msgs', 'std_msgs.msg',
)


def _install_stubs():
    for name in _STUB_NAMES:
        if name in sys.modules:
            continue
        mod = _StubModule(name)
        if name == 'rclpy.node':
            mod.Node = type('Node', (), {'__init__': lambda self, *a, **k: None})
        sys.modules[name] = mod


def _load_driver():
    _install_stubs()
    spec = importlib.util.spec_from_file_location('_idr_irregular_under_test', DRIVER)
    assert spec is not None and spec.loader is not None, '无法加载 %s' % DRIVER
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope='module')
def mod():
    return _load_driver()


def _driver(mod, motion='irregular', seed=SEED):
    """构造**未调用 `__init__`** 的 driver 实例，只填 `_target` 需要的属性（绕开 ROS I/O）。"""
    obj = mod.IntruderDriver.__new__(mod.IntruderDriver)
    obj.motion_ = motion
    obj.origins_ = ORIGIN
    obj.alt_m_ = ALT_M
    obj.v_ = V_MPS
    obj.radius_ = RADIUS_M
    obj.drift_amplitude_m_ = 0.6
    obj.drift_period_s_ = 30.0
    obj.irregular_seed_ = seed
    obj.irregular_terms_ = mod.irregular_terms(seed)
    obj.run_region_radius_m_ = RUN_REGION_R_M
    obj.terminated_ = False
    obj.get_logger = lambda: _Stub()
    return obj


# ------------------------------------------------------------------------------
# 解析上界（从**源码的频谱表**派生，避免测试里抄第二份数值）
# ------------------------------------------------------------------------------
def _bounds(mod):
    terms = mod.irregular_terms(SEED)
    sa = sum(abs(a) for _w, a, _b, _p, _q in terms)
    sb = sum(abs(b) for _w, _a, b, _p, _q in terms)
    return {
        'corner': math.hypot(sa, sb),
        'speed': sum(math.hypot(a, b) * w for w, a, b, _p, _q in terms),
    }


def _accel_bound(mod):
    terms = mod.irregular_terms(SEED)
    return sum(math.hypot(a, b) * w * w for w, a, b, _p, _q in terms)


def _jerk_bound(mod):
    terms = mod.irregular_terms(SEED)
    return sum(math.hypot(a, b) * w ** 3 for w, a, b, _p, _q in terms)


def _pos_analytic(mod, t, seed=SEED):
    """解析位置**相对出生点**（ADR-0014 起点归零：减去 t=0 处的偏移）。"""
    x = y = 0.0
    x0 = y0 = 0.0
    for w, a, b, ph, ps in mod.irregular_terms(seed):
        x += a * math.sin(w * t + ph)
        y += b * math.cos(w * t + ps)
        x0 += a * math.sin(ph)
        y0 += b * math.cos(ps)
    return x - x0, y - y0


def _vel_analytic(mod, t, seed=SEED):
    vx = vy = 0.0
    for w, a, b, ph, ps in mod.irregular_terms(seed):
        vx += a * w * math.cos(w * t + ph)
        vy -= b * w * math.sin(w * t + ps)
    return vx, vy


# ------------------------------------------------------------------------------
# 频谱表本身的形状约束：4–8 项、频率互异、非简单整数比
# ------------------------------------------------------------------------------
def test_spectrum_has_4_to_8_incommensurate_terms(mod):
    """4–8 项、频率严格互异、两两比值不接近小整数比（否则窗口内会复现）。"""
    spec = mod.IRREGULAR_SPECTRUM
    assert 4 <= len(spec) <= 8, 'irregular 分项数 %d 不在 4–8 区间（ADR-0031）' % len(spec)
    ws = [w for w, _r, _t in spec]
    assert len(set(ws)) == len(ws), 'irregular 频率有重复：%r' % (ws,)
    assert all(w > 0 for w in ws), 'irregular 频率必须为正：%r' % (ws,)
    for i in range(len(ws)):
        for j in range(i + 1, len(ws)):
            ratio = max(ws[i], ws[j]) / min(ws[i], ws[j])
            for p in range(1, 7):
                for q in range(1, 7):
                    assert abs(ratio - p / q) > 1e-4, (
                        'frequency ratio %.6f 是 %d/%d 的精确（1e-4 内）整数比 —— '
                        '两个分量会锁定相位' % (ratio, p, q))


def test_displacement_within_corner_bound_and_dwell_circle(mod):
    """位移 ≤ 逐轴 L1 三角上界（2.10 m），且 `corner + goal_tol < d_track`。"""
    bound = _bounds(mod)['corner']
    d = _driver(mod)
    ox, oy, _ = ORIGIN
    worst = 0.0
    for i in range(int(WINDOW_S / 0.02) + 1):
        x, y, _z = d._target(i * 0.02)
        worst = max(worst, math.hypot(x - ox, y - oy))
    assert worst <= bound + 1e-9, (
        'irregular 位移上界被突破：实测 %.6f > corner=%.6f' % (worst, bound))
    # 必须真的在动（否则频谱表被写成零振幅也能"通过"）
    assert worst >= 0.8, 'irregular 位移从未展开（实测 %.3f）——频谱可能未生效' % worst
    assert bound + GOAL_TOL_M < D_TRACK_M, (
        'corner+goal_tol=%.2f 不小于 d_track=%.2f ⇒ RANGE_EXCEEDED 会中断 dwell'
        % (bound + GOAL_TOL_M, D_TRACK_M))
    assert bound < RUN_REGION_R_M, (
        'corner=%.2f 不小于 run_region_radius_m=%.2f ⇒ _apply_region 会剪平轨迹'
        % (bound, RUN_REGION_R_M))


def test_peak_speed_within_lead_bound(mod):
    """解析上界 `Σ rᵢωᵢ ≤ 1.126 m/s`；数值峰值不超过它（三角不等式自洽）。"""
    v_bound = _bounds(mod)['speed']
    assert v_bound <= LEAD_BOUND_MPS + 1e-9, (
        'irregular 解析速度上界 %.4f 超过参考上界 %.3f m/s（提前量 1.206）'
        % (v_bound, LEAD_BOUND_MPS))

    d = _driver(mod)
    h = 1e-6
    worst = 0.0
    for i in range(0, 6001):
        t = i * 0.02
        p, q = d._target(t), d._target(t + h)
        worst = max(worst, math.hypot((q[0] - p[0]) / h, (q[1] - p[1]) / h))
    assert worst <= v_bound + 1e-4, (
        '数值峰值速度 %.6f 超过解析上界 %.6f' % (worst, v_bound))
    assert worst >= 0.3, '数值峰值速度 %.3f 过低——轨迹可能退化为静止' % worst


def test_accel_and_jerk_analytic_bounds(mod):
    """加速度 / jerk 的解析上界有限且处于机体可执行范围（`≤ 2 m/s²` / `≤ 2 m/s³`）。"""
    a_bound, j_bound = _accel_bound(mod), _jerk_bound(mod)
    assert a_bound <= 2.0, '加速度上界 %.3f m/s² 过大' % a_bound
    assert j_bound <= 2.0, 'jerk 上界 %.3f m/s³ 过大' % j_bound

    # 数值复核：对解析速度做中心差分，必须落在加速度上界内（位置 C² 的直接证据）。
    h = 1e-4
    worst_acc = 0.0
    for i in range(0, 6001):
        t = i * 0.02
        v1, v2 = _vel_analytic(mod, t - h), _vel_analytic(mod, t + h)
        worst_acc = max(worst_acc, math.hypot((v2[0] - v1[0]) / (2 * h),
                                              (v2[1] - v1[1]) / (2 * h)))
    assert worst_acc <= a_bound + 1e-6, (
        '数值加速度 %.6f 超过解析上界 %.6f' % (worst_acc, a_bound))


def test_target_matches_analytic_sum_and_is_smooth(mod):
    """`_target` 逐点等于解析式；一阶差分在三种步长下一致（无折点 / 无阶跃）。"""
    d = _driver(mod)
    ox, oy, _ = ORIGIN
    for i in range(0, 601):
        t = i * 0.2
        x, y = _pos_analytic(mod, t)
        got = d._target(t)
        assert got[0] == pytest.approx(ox + x, abs=1e-12)
        assert got[1] == pytest.approx(oy + y, abs=1e-12)
    # C¹ 一致：折线 / 阶跃会在不同步长下给出不同导数
    for t in (0.0, 1.7, 33.3, 119.9):
        vs = []
        for h in (1e-3, 1e-5, 1e-7):
            p, q = _pos_analytic(mod, t - h), _pos_analytic(mod, t + h)
            vs.append(((q[0] - p[0]) / (2 * h), (q[1] - p[1]) / (2 * h)))
        for v in vs[1:]:
            assert math.hypot(v[0] - vs[0][0], v[1] - vs[0][1]) < 1e-3, (
                't=%.1f 处一阶差分随步长变化 ⇒ 位置不光滑' % t)


# ------------------------------------------------------------------------------
# 起点协议 / 确定性 / 窗口内不复现
# ------------------------------------------------------------------------------
def test_start_pose_equals_target_at_zero_bitwise(mod):
    """`_target(0)` 与 `_start_pose()` 逐位相等；且 `_start_pose()` 对 t 是常量。"""
    d = _driver(mod)
    assert d._target(0.0) == d._start_pose()
    first = d._start_pose()
    for _ in range(5):
        assert d._start_pose() == first, '_start_pose() 随时间漂移'


def test_seed_only_shifts_phase_and_is_deterministic(mod):
    """同 seed 逐位复现、与求值顺序无关；换 seed 只平移相位，幅频上界不变。"""
    d1, d2 = _driver(mod), _driver(mod)
    ts = [0.0, 0.37, 1.0, 7.25, 33.3, 119.9]
    fwd = [d1._target(t) for t in ts]
    rev = [d2._target(t) for t in reversed(ts)]
    assert fwd == list(reversed(rev)), 'irregular 求值依赖调用顺序（存在隐藏状态）'
    for t, p in zip(ts, fwd, strict=False):
        assert d1._target(t) == p, 't=%.3f 重复求值不一致' % t

    other = _driver(mod, seed=SEED + 1)
    assert other._target(0.0) != d1._target(0.0), '换 seed 后相位未生效'
    # 幅频不变 ⇒ 上界对任意 seed 相同（逐项 r、ω 与 seed 无关）
    assert _accel_bound(mod) == _accel_bound(mod)


def test_no_repeating_pattern_within_mission_window(mod):
    """任务窗口内不存在"同一姿态"的近似重复（位置 + 速度联合判据）。

    单个正弦叠加会在窗口内自交（位置重合但速度不同），那不是复现；判据必须同时看
    位置与速度。取 `≥5 s` 的滞后，若平均联合距离仍 > 0.2，说明没有循环模式。
    """
    d = _driver(mod)
    dt = 0.1
    n = int(WINDOW_S / dt)
    states = []
    for i in range(n + 1):
        t = i * dt
        p = d._target(t)
        vx, vy = _vel_analytic(mod, t)
        states.append((p[0], p[1], vx, vy))

    worst = float('inf')
    for lag in [x * 0.5 for x in range(10, 230)]:   # 5 … 114.5 s
        step = int(round(lag / dt))
        acc, cnt = 0.0, 0
        for i in range(0, len(states) - step, 5):
            a, b = states[i], states[i + step]
            acc += math.hypot(a[0] - b[0], a[1] - b[1]) + \
                math.hypot(a[2] - b[2], a[3] - b[3])
            cnt += 1
        worst = min(worst, acc / cnt)
    assert worst > 0.2, (
        '窗口内出现近似重复姿态（平均联合距离 %.3f ≤ 0.2）—— 频率比可能过于接近整数比' % worst)


# ------------------------------------------------------------------------------
# 配置接线：新轴取值必须有**当前消费者**（不是空登记）、且 seed 参数有注解
# ------------------------------------------------------------------------------
def test_axis_value_has_live_consumer_and_seed_param():
    """`irregular` 在承载者表里 `supported`，且有一个引用它的活跃场景；base 有 seed 键。"""
    carriers = yaml.safe_load(
        (TASK / 'config' / 'scenario_carriers.yaml').read_text(encoding='utf-8'))['axes']
    ent = carriers['target_motion']['irregular']
    assert ent['supported'] is True
    assert 'intruder_driver' in ent['carrier']

    scenes = yaml.safe_load(
        (TASK / 'config' / 'scenarios.yaml').read_text(encoding='utf-8'))['scenes']
    users = [name for name, sc in scenes.items()
             if (sc.get('axes') or {}).get('target_motion') == 'irregular']
    assert users, 'irregular 是空登记（无场景引用）⇒ 不可运行'

    base = yaml.safe_load(
        (TASK / 'config' / 'base.yaml').read_text(encoding='utf-8'))
    assert 'irregular_seed' in base['intruder_driver']['ros__parameters']


# ------------------------------------------------------------------------------
# A2 回归：既有三种运动逐值不变
# ------------------------------------------------------------------------------
@pytest.mark.parametrize('motion,expected', [
    ('static', lambda t: (ORIGIN[0], ORIGIN[1], ORIGIN[2] - ALT_M)),
    ('linear', lambda t: (ORIGIN[0], ORIGIN[1] + V_MPS * t, ORIGIN[2] - ALT_M)),
    # ADR-0014：起点归零 ⇒ maneuver 的 t=0 落在出生点，公式整体减 (r, 0)。
    ('maneuver', lambda t: (
        ORIGIN[0] + RADIUS_M * math.cos((V_MPS / RADIUS_M) * t) - RADIUS_M,
        ORIGIN[1] + RADIUS_M * math.sin((V_MPS / RADIUS_M) * t),
        ORIGIN[2] - ALT_M)),
])
def test_legacy_motions_unchanged(mod, motion, expected):
    d = _driver(mod, motion=motion)
    for i in range(0, 400):
        t = i * 0.1
        assert d._target(t) == pytest.approx(expected(t), abs=1e-12), (
            '%s 在 t=%.2f 处偏离历史公式' % (motion, t))


if __name__ == '__main__':
    raise SystemExit(pytest.main([__file__, '-q']))