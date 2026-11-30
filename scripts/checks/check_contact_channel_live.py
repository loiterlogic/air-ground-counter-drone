#!/usr/bin/env python3
"""接触真值通道正控（按需运行，不进离线冒烟）。

在独立 Gazebo 世界中，车以有效净空出生并静置；DDS 订阅匹配后，通过普通实体创建
在车体上方放入唯一命名的被动障碍。只有同一条 Contacts 的同一个接触对同时含
车体碰撞体和该障碍才通过。地面接触、跨接触对拼接、未收到消息均不能通过。

用法：python3 scripts/checks/check_contact_channel_live.py（使用已有 Jazzy / install）
不能建立私有网络、IPC、/dev/shm 和 PID 命名空间时拒绝启动仿真。
"""

from __future__ import annotations

import argparse
from collections import deque
from contextlib import ExitStack
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import uuid
from xml.etree import ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
WORLD = 'agc_world'  # 保留生产 contact 桥所需的世界作用域。
CONTACT_TOPIC = '/agc/ground/contact'
CAR_COLLISION = ['agc_car', 'car/base_link', 'base_collision']


def _matching_contact(contacts, probe):
    for contact in contacts:
        pair = contact.collision1.name, contact.collision2.name
        a, b = (name.split('::')[-3:] for name in pair)
        obstacle = [probe, 'body', 'collision']
        if (a == CAR_COLLISION and b == obstacle) or (b == CAR_COLLISION and a == obstacle):
            return pair
    return None


def _fixture(tmp, sim_share):
    car = ET.fromstring(subprocess.check_output([
        'xacro', str(sim_share / 'models/agc_car/agc_car.sdf.xacro'), 'enable_lidar:=false',
    ], timeout=15)).find("model[@name='agc_car']")
    if car is None or car.find('pose') is not None:
        raise RuntimeError('未取得预期的车模')
    # 默认车轮半径 0.17775 m，轮轴相对车体 z=0.035 m；平地顶部 z=0。
    ET.SubElement(car, 'pose').text = '0 0 0.15 0 0 0'
    sdf = ET.fromstring(f'''<sdf version="1.8"><world name="{WORLD}">
      <physics name="probe" type="ignored">
        <max_step_size>0.001</max_step_size><real_time_factor>1</real_time_factor>
      </physics>
      <model name="ground_plane"><static>true</static><pose>0 0 -0.05 0 0 0</pose>
        <link name="ground"><collision name="collision">
          <geometry><box><size>20 20 0.1</size></box></geometry>
        </collision></link>
      </model>
    </world></sdf>''')
    world = sdf.find('world')
    for filename, system in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                             ('contact', 'Contact')]:
        ET.SubElement(world, 'plugin', filename=f'gz-sim-{filename}-system',
                      name=f'gz::sim::systems::{system}')
    world.append(car)
    path = tmp / 'contact.sdf'
    ET.ElementTree(sdf).write(path, encoding='utf-8')
    return path


def _stop(proc):
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def _run(ready_timeout):
    if os.getpid() != 1:
        raise RuntimeError('必须由脚本入口建立私有命名空间')
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_prefix
    from google.protobuf.text_format import MessageToString
    from gz.msgs10.clock_pb2 import Clock
    from gz.msgs10.entity_factory_pb2 import EntityFactory
    from gz.transport13 import Node
    from ros_gz_interfaces.msg import Contacts

    with tempfile.TemporaryDirectory(prefix='agc-contact-probe-') as directory:
        tmp = Path(directory)
        probe = f'contact_probe_{uuid.uuid4().hex}'
        os.environ.update(HOME=directory, XDG_CACHE_HOME=str(tmp / 'cache'),
                          ROS_HOME=str(tmp / 'ros'), ROS_LOG_DIR=str(tmp / 'log'),
                          ROS_DOMAIN_ID=str(1 + int(probe[-4:], 16) % 100),
                          ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET',
                          RMW_IMPLEMENTATION='rmw_fastrtps_cpp',
                          FASTDDS_BUILTIN_TRANSPORTS='UDPv4',
                          GZ_PARTITION=probe, GZ_IP='127.0.0.1')
        for key in ('ROS_DISCOVERY_SERVER', 'ROS_STATIC_PEERS', 'ROS_LOCALHOST_ONLY',
                    'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE',
                    'GZ_SIM_SERVER_CONFIG_PATH'):
            os.environ.pop(key, None)
        prefix = Path(get_package_prefix('agc_sim'))
        share = prefix / 'share/agc_sim'
        os.environ.update(GZ_SIM_RESOURCE_PATH=str(share / 'models'),
                          GZ_SIM_SYSTEM_PLUGIN_PATH=str(prefix / 'lib'))
        bridge = Path(get_package_prefix('ros_gz_bridge')) / 'lib/ros_gz_bridge/parameter_bridge'
        bridge_cfg = tmp / 'bridge.yaml'
        entries = yaml.safe_load((share / 'config/bridge.yaml').read_text())
        rows = [entry for entry in entries if entry.get('ros_topic_name') == CONTACT_TOPIC]
        if len(rows) != 1 or rows[0].get('direction') != 'GZ_TO_ROS':
            raise RuntimeError('生产 bridge.yaml 必须定义唯一只读 contact 桥')
        bridge_cfg.write_text(yaml.safe_dump(rows))
        world_path = _fixture(tmp, share)
        service = f'/world/{WORLD}/create'
        gz = Node()
        sim_ns = 0

        def on_clock(msg):
            nonlocal sim_ns
            sim_ns = msg.sim.sec * 1_000_000_000 + msg.sim.nsec

        if not gz.subscribe(Clock, f'/world/{WORLD}/clock', on_clock):
            raise RuntimeError('不能订阅独立世界时钟')

        pair = None

        def on_contacts(msg):
            nonlocal pair
            pair = pair or _matching_contact(msg.contacts, probe)

        try:
            with ExitStack() as stack:
                procs = []
                for label, command in (
                    ('gazebo', ['gz', 'sim', '-s', '-r', '-v', '3', str(world_path)]),
                    ('bridge', [str(bridge), '--ros-args', '-p', f'config_file:={bridge_cfg}']),
                ):
                    log = stack.enter_context((tmp / f'{label}.log').open('w'))
                    proc = subprocess.Popen(command, cwd=tmp, stdout=log, stderr=subprocess.STDOUT)
                    procs.append((label, proc))
                    stack.callback(_stop, proc)

                rclpy.init(args=[])
                stack.callback(rclpy.try_shutdown)
                node = rclpy.create_node('contact_probe')
                stack.callback(node.destroy_node)
                sub = node.create_subscription(Contacts, CONTACT_TOPIC, on_contacts, 10)

                def wait_until(predicate, deadline, failure):
                    while time.monotonic() < deadline:
                        for label, proc in procs:
                            if proc.poll() is not None:
                                raise RuntimeError(f'{label} 提前退出（{proc.returncode}）')
                        if predicate():
                            return
                        rclpy.spin_once(node, timeout_sec=0.1)
                    raise RuntimeError(failure)

                # 让四轮在平地上稳定，且确认 ROS 订阅已匹配，才释放障碍。
                wait_until(lambda: sim_ns >= 500_000_000 and sub.get_publisher_count() > 0
                           and service in gz.service_list(), time.monotonic() + ready_timeout,
                           '独立世界或 contact 桥未就绪')
                request = EntityFactory()
                request.name = probe
                request.allow_renaming = False
                request.pose.position.z = 0.75  # 箱底 z=0.65；初始与车体留有间隙。
                request.pose.orientation.w = 1.0
                request.sdf = f'''<sdf version="1.8"><model name="{probe}"><link name="body">
                  <collision name="collision"><geometry><box><size>0.25 0.25 0.2</size>
                  </box></geometry></collision>
                </link></model></sdf>'''
                # 另一个进程发同步请求：Gazebo 时钟的 Python 回调不能阻塞服务响应。
                created = subprocess.run([
                    'gz', 'service', '-s', service, '--reqtype', 'gz.msgs.EntityFactory',
                    '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
                    '--req', MessageToString(request),
                ], capture_output=True, text=True, timeout=8, check=False)
                if created.returncode != 0 or created.stdout.strip() != 'data: true':
                    raise RuntimeError(f'被动障碍创建未获确认：{created.stdout} {created.stderr}')
                wait_until(lambda: pair is not None, time.monotonic() + 10,
                           f'未收到车体与 {probe} 处于同一接触对的消息')
                print(f'PASS：{CONTACT_TOPIC}: collision1={pair[0]} collision2={pair[1]}')
        except (RuntimeError, OSError) as exc:
            print(f'FAIL：{exc}', file=sys.stderr)
            for log in sorted(tmp.glob('*.log')):
                with log.open(errors='replace') as stream:
                    print(f'--- {log.name} ---\n' + ''.join(deque(stream, maxlen=15)), file=sys.stderr)
            return 1
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--ready-timeout-s', type=float, default=90.0)
    args = parser.parse_args(argv)
    if not math.isfinite(args.ready_timeout_s) or args.ready_timeout_s <= 0:
        parser.error('--ready-timeout-s 必须是有限正数')
    try:
        os.execvp('unshare', [
            'unshare', '--user', '--map-root-user', '--net', '--ipc', '--pid', '--fork',
            '--kill-child', '--mount-proc', 'bash', '-c',
            'ip link set lo up multicast on && mount -t tmpfs tmpfs /dev/shm && '
            'source /opt/ros/jazzy/setup.bash && source "$1/install/setup.bash" && '
            'exec "$2" -B -c "import runpy, sys; '
            'sys.exit(runpy.run_path(sys.argv[1])[\'_run\'](float(sys.argv[2])))" "$3" "$4"',
            'contact-probe', str(ROOT), sys.executable, str(Path(__file__).resolve()),
            str(args.ready_timeout_s),
        ])
    except OSError as exc:
        print(f'FAIL：无法启动私有命名空间：{exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
