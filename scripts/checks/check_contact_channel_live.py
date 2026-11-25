#!/usr/bin/env python3
"""接触真值通道**正控**：证明 `GZ contact sensor → /agc/ground/contact` 仍然通报**障碍名**。

## 为什么必须有这个正控

`collision_count` 的唯一真值是 GZ 接触（ADR-0010 的 `gz_contact_v1`）。但「没有接触消息」
有两种原因，产物里长得一模一样：**真没碰撞** 与 **通道没起来**。后者曾被当成前者用过
一整轮（`contact_msgs_received=0` 覆盖 85 个 run，而当时的解释只有「缺测」）。

## 判据

1. 世界 + 车 + `ros_gz_bridge` 起来，且 `scene_spawn_gate` 报 `结果 READY`；
2. 把车 teleport 进 `yard` 的 `hut_s`（3 × 2.2 m，脱离地面）；
3. `/agc/ground/contact` 收到一条 `Contacts`，其中一侧名含 `agc_car`，
   另一侧含 `hut_s` —— **障碍名**，不是 `ground_plane`。

只有 3 成立才算通道活着：地面接触被 `run_logger` 排除（复位沉入场坪属建模产物），
所以「撞地面」证明不了碰撞真值能用。

## 边界

* 本脚本**只读**世界与模型配置、不写项目文件；临时世界 SDF 与日志落 `tempfile`；
* 会启 GZ（server-only + `--headless-rendering`）与 `ros_gz_bridge`，约 20 s；**不进冒烟**
  （冒烟前提是不启仿真），按需在证据核查里跑；
* GUI 不启动；`HOME` 不可写时自动落到临时目录（`.gz` / `.sdformat` 缓存）。

用法：
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 scripts/checks/check_contact_channel_live.py
"""

from __future__ import annotations

import argparse
import os
import re
import subprocess
import sys
import tempfile
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
ROS_SETUP = '/opt/ros/jazzy/setup.bash'
WS_SETUP = os.path.join(ROOT, 'install', 'setup.bash')
HUT = ('hut_s', 10.5, -14.0)


def _env(tmp: str) -> dict:
    env = dict(os.environ)
    env.setdefault('GZ_SIM_SYSTEM_PLUGIN_PATH',
                   os.path.join(ROOT, 'install', 'agc_sim', 'lib'))
    for key in ('ROS_HOME', 'ROS_LOG_DIR'):
        env[key] = os.path.join(tmp, key.lower())
    if not _writable(env.get('HOME', '')):
        env['HOME'] = os.path.join(tmp, 'home')
    env['XDG_CACHE_HOME'] = os.path.join(tmp, 'cache')
    os.makedirs(env['HOME'], exist_ok=True)
    return env


def _writable(path: str) -> bool:
    try:
        return bool(path) and os.access(path, os.W_OK)
    except OSError:
        return False


def _shell(cmd: str) -> str:
    pre = []
    for setup in (ROS_SETUP, WS_SETUP):
        if os.path.isfile(setup):
            pre.append('. %s >/dev/null 2>&1' % setup)
    pre.append('cd %s' % ROOT)
    pre.append(cmd)
    return ' && '.join(pre)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--ready-timeout-s', type=float, default=90.0)
    args = ap.parse_args(argv)

    tmp = tempfile.mkdtemp(prefix='agc-contact-probe-')
    log_path = os.path.join(tmp, 'world.log')
    env = _env(tmp)
    launch = ('ros2 launch agc_sim world_bringup.launch.py world_map:=yard '
              "gz_args:='-s -r -v 3 --headless-rendering'")
    with open(log_path, 'w', encoding='utf-8') as log:
        proc = subprocess.Popen(['bash', '-c', _shell(launch)], cwd=ROOT, env=env,
                                stdout=log, stderr=subprocess.STDOUT)
    try:
        if not _wait_ready(log_path, proc, args.ready_timeout_s):
            print('FAIL：世界未就绪（见 %s）' % log_path)
            return 1
        pose = ('{entity: {name: "agc_car", type: 2}, pose: {position: '
                '{x: %s, y: %s, z: 0.143}, orientation: {w: 1.0}}}' % (HUT[1], HUT[2]))
        subprocess.run(['bash', '-c', _shell(
            'ros2 service call /world/agc_world/set_pose '
            'ros_gz_interfaces/srv/SetEntityPose %r' % pose)],
            cwd=ROOT, env=env, stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL, timeout=30, check=False)
        # 取**整窗**而不是 `--once`：复位/静止时的地面接触会持续发，首条不一定是撞那一下。
        out = subprocess.run(
            ['bash', '-c', _shell(
                'timeout 8 ros2 topic echo /agc/ground/contact')],
            cwd=ROOT, env=env, capture_output=True, text=True, timeout=40, check=False)
        text = (out.stdout or '') + (out.stderr or '')
        names = sorted(set(re.findall(r'name: (\S+)', text)))
        print('contact names: %s' % (names or '<none>'))
        ok = any('agc_car' in n for n in names) and any(HUT[0] in n for n in names)
        if ok:
            print('PASS：接触真值通道活着，且报出障碍名 %r（%s）' % (HUT[0], ', '.join(names)))
            return 0
        print('FAIL：未取得含 %r 的接触消息（判据见 ADR-0010 的接触真值一节）' % HUT[0])
        return 1
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            proc.kill()


def _wait_ready(log_path: str, proc: subprocess.Popen, timeout_s: float) -> bool:
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if proc.poll() is not None:
            return False
        with open(log_path, encoding='utf-8', errors='replace') as f:
            if '结果 READY' in f.read():
                return True
        time.sleep(1.0)
    return False


if __name__ == '__main__':
    sys.exit(main())