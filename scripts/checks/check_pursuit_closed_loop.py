"""闭环离线仿真：用 `pursuit` 律跟一条弯曲路径，验证收敛而非振动。

不是性能基准，是**定性判据**：初始偏差给定后，横向误差必须单调收敛到 0 附近，
且不出现"航向对齐了但一直横切"的旧律特征。倒车不参与。

用法：python3 scripts/checks/check_pursuit_closed_loop.py
"""

import math
import os
import sys

# 纯逻辑模块（`agc_rl/pursuit.py`）直接从源码树导入：本核查**不需要** ROS 环境、
# 也不该要求先 `source install/setup.bash`（否则它在 `run_all` 里会静默变成 ImportError）。
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__)))),
    'src', 'agc_rl'))

from agc_rl import pursuit  # noqa: E402

PARAMS = {
    'v_max': 1.5, 'w_max': 2.0,
    'a_acc': 0.8, 'a_brake': 1.0, 'a_lat': 1.0, 'w_acc': 2.0,
    'k_x': 1.0, 'k_theta': 1.5, 'k_y': 1.0, 'k_lateral': 0.8,
    # 前视弧长：与生产 `rl.yaml` 的 `path.lookahead_m` 同值。参考点取投影点 + 前视，
    # 速度剖面也在该点取值 —— 静止起步时 `profile[投影点]` 恒为 0，不能当前馈。
    'lookahead_m': 1.0,
}

DT = 0.05


class Path:
    """最小 Path 桩：只提供 `poses[i].pose.position`。"""
    def __init__(self, pts):
        self.poses = []
        for x, y in pts:
            pos = type('P', (), {'x': x, 'y': y})()
            quat = type('Q', (), {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0})()
            pose = type('Pose', (), {'position': pos, 'orientation': quat})()
            self.poses.append(type('PS', (), {'pose': pose})())


def arc(radius, span_rad, step_m=0.25):
    """沿圆弧采样点（世界系，圆心在原点，从 (radius, 0) 逆时针）。"""
    n = max(2, int(radius * span_rad / step_m))
    return [(radius * math.cos(i * span_rad / n), radius * math.sin(i * span_rad / n))
            for i in range(n + 1)]


def simulate(path_pts, x0, y0, yaw0, steps=600):
    path = Path(path_pts)
    x, y, yaw, v = x0, y0, yaw0, 0.0
    errors = []
    for _ in range(steps):
        ref = pursuit.reference(
            path, (x, y),
            dict(PARAMS, search_dist_m=0.0, robot_yaw=yaw, start_speed=v))
        if ref is None:
            break
        cmd_v, cmd_w = pursuit.tracking_command(ref, PARAMS)
        # 一阶执行近似（差速车体速 + 角速度），模拟控制周期
        v += max(-PARAMS['a_brake'], min(PARAMS['a_acc'], (cmd_v - v) / DT)) * DT
        v = max(0.0, v)
        w = cmd_w
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        yaw += w * DT
        errors.append(abs(ref['e_y']))
        if ref['index'] >= len(path_pts) - 1 and abs(ref['e_y']) < 0.02:
            break
    return errors


def main():
    fails = []

    # ① 直线：初始横向偏 0.6 m、航向偏 0.3 rad → 必须收敛
    line = [(x * 0.25, 0.0) for x in range(160)]
    errs = simulate(line, 1.0, 0.6, 0.3)
    if not errs:
        fails.append('直线：未产生任何跟踪步')
    elif errs[-1] > 0.05:
        fails.append('直线：横向误差未收敛（末值 %.3f m）' % errs[-1])
    elif errs[-1] > errs[0]:
        fails.append('直线：横向误差发散（%.3f → %.3f）' % (errs[0], errs[-1]))

    # ② 圆弧：半径 3 m，从圆弧**内侧偏离 0.4 m** 起步 → 必须收敛且贴弧
    circle = arc(3.0, math.pi * 1.5)
    errs = simulate(circle, 2.6, 0.0, 0.0, steps=1500)
    if not errs:
        fails.append('圆弧：未产生任何跟踪步')
    elif errs[-1] > 0.10:
        fails.append('圆弧：横向误差未收敛（末值 %.3f m）' % errs[-1])

    # ③ 不发散：横向误差峰值受**路径曲率尺度**约束，不得越修越偏。
    # 圆弧用例起点就在圆弧上（初始误差 0），故用绝对上限而非倍数：
    # 半径 3 m 的弧上允许的瞬时偏差取 0.5 m（小于半径的 1/5）。
    if errs and max(errs) > 0.5:
        fails.append('圆弧：横向误差峰值 %.3f m 超出曲率尺度上限 0.5 m' % max(errs))

    # ④ 直线用例仍按初始偏差的倍数判（它确实从 0.6 m 起步）
    errs_line = simulate(line, 1.0, 0.6, 0.3, steps=1500)
    if errs_line and max(errs_line) > 3.0 * errs_line[0] + 0.2:
        fails.append('直线：横向误差放大（初始 %.3f → 峰值 %.3f）'
                     % (errs_line[0], max(errs_line)))

    # ⑤ **大横向偏差**：这是"只有前视点 + 航向 P"的旧律唯一修不回来的工况 ——
    # 航向对齐后仍带着横向残余，只能靠反复超调。律必须在有限步内收敛到 0.05 m 内。
    errs_big = simulate(line, 2.0, 2.0, 0.0, steps=2000)
    if not errs_big:
        fails.append('大偏差：未产生任何跟踪步')
    elif errs_big[-1] > 0.05:
        fails.append('大偏差（2.0 m 起）：横向误差未收敛（末值 %.3f m）' % errs_big[-1])
    else:
        settle = next((i for i, e in enumerate(errs_big) if e < 0.05), -1)
        if settle > 300:
            fails.append('大偏差：收敛过慢（%d 拍 / %.1f s）' % (settle, settle * DT))

    if fails:
        print('失败：')
        for f in fails:
            print('  -', f)
        return 1
    print('通过：直线与圆弧闭环均收敛，无横向放大')
    return 0


if __name__ == '__main__':
    sys.exit(main())
