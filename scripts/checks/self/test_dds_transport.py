#!/usr/bin/env python3
"""DDS 传输 / 发现范围选择器的契约测试（2026-11-04）。

守护的是**新铁律**：选择依据只能是"本机能力探测"，不能是写死的 `LOCALHOST`。

为什么需要这组测试：旧铁律（必须 `LOCALHOST`）在本机隐含前提是 `lo` 带 `IFF_MULTICAST`；
该前提不成立时整链零送达，而代码里没有任何地方会察觉。这里把判据钉死，防止回退。
底层机制与实测矩阵见 docs/conventions/整链排障速查.md#dds-transport。
"""

import os
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'demo'))

import dds_transport  # noqa: E402

@pytest.fixture(autouse=True)
def _ignore_ambient_policy(monkeypatch):
    """这些用例校验选择器本身，不能被外部 `AGC_DDS_TRANSPORT_POLICY` 强制改写。"""
    monkeypatch.delenv(dds_transport.ENV_POLICY, raising=False)


IFF_UP = 0x1
IFF_LOOPBACK = 0x8
# 本机实测值（WSL2）：只有 UP|LOOPBACK，没有 IFF_MULTICAST。
FLAGS_NO_MC = IFF_UP | IFF_LOOPBACK          # 0x9
FLAGS_WITH_MC = FLAGS_NO_MC | dds_transport.IFF_MULTICAST   # 0x1009


def test_the_actual_machine_flags_are_readable():
    """必须真能读到 lo 标志；读不到就退化成保守 False（不是崩，也不是默认"有组播"）。"""
    flags = dds_transport.lo_flags()
    assert flags is None or (isinstance(flags, int) and flags >= 0)


def test_multicast_capable_lo_keeps_historic_localhost_behaviour():
    """原生 Linux（lo 有组播）→ 维持既有 LOCALHOST + 不改传输。行为不得漂移。"""
    assert dds_transport.select(FLAGS_WITH_MC) == 'localhost-udp'
    env = dds_transport.env_for(flags=FLAGS_WITH_MC)
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'
    # None = 明确要求删除该变量（继承 rmw 默认），与历史行为一致
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] is None


def test_lo_without_multicast_never_selects_localhost():
    """本机（lo 无组播）→ **禁止** LOCALHOST；必须是 SUBNET + SHM（唯一实测可用组合）。"""
    assert dds_transport.select(FLAGS_NO_MC) == 'subnet-shm'
    env = dds_transport.env_for(flags=FLAGS_NO_MC)
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SUBNET'
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] == 'SHM'


def test_unknown_flags_are_conservative():
    """读不到标志时不得假设"有组播"——否则会静默选回失效的 LOCALHOST。"""
    assert dds_transport.lo_has_multicast(None) is False
    assert dds_transport.select(None) == 'subnet-shm'


@pytest.mark.parametrize('policy,expected', [
    ('localhost-udp', ('LOCALHOST', None)),
    ('subnet-shm', ('SUBNET', 'SHM')),
    ('subnet-udp', ('SUBNET', None)),
])
def test_explicit_policies_are_honoured(policy, expected):
    """显式覆盖必须胜出——A/B 与排障需要一个确定口子。"""
    env = dds_transport.env_for(policy=policy)
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == expected[0]
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] == expected[1]


def test_unknown_policy_raises_instead_of_silently_defaulting():
    with pytest.raises(ValueError):
        dds_transport.resolve('not-a-policy')


def test_env_var_override_is_read(monkeypatch):
    monkeypatch.setenv(dds_transport.ENV_POLICY, 'subnet-udp')
    env = dds_transport.env_for()
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SUBNET'
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] is None


def test_apply_removes_stale_transport_when_not_needed():
    """切到 localhost-udp 时必须**删掉**遗留的 FASTDDS_BUILTIN_TRANSPORTS，不能留着。"""
    target = {'FASTDDS_BUILTIN_TRANSPORTS': 'SHM'}
    resolved = dds_transport.apply(target, policy='localhost-udp')
    assert resolved == 'localhost-udp'
    assert 'FASTDDS_BUILTIN_TRANSPORTS' not in target
    assert target['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'LOCALHOST'


def test_workers_can_still_force_udp_for_isolation():
    """ADR-0020：worker 要禁 SHM。策略表不提供该组合，由调用方覆盖后钉死——回归保护。"""
    env = {}
    dds_transport.apply(env, flags=FLAGS_NO_MC)
    assert env.get('FASTDDS_BUILTIN_TRANSPORTS') == 'SHM'   # 探测会选 SHM
    env['FASTDDS_BUILTIN_TRANSPORTS'] = 'UDPv4'            # worker 覆盖
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] == 'UDPv4'


def test_host_discovery_does_not_reenable_shm(monkeypatch, tmp_path):
    monkeypatch.setenv('AGC_DDS_DISCOVERY_UDP_ONLY', '1')
    env = dds_transport.env_for(policy='discovery-server', tmpdir=str(tmp_path), discovery_port=46883)
    profile = Path(env['FASTRTPS_DEFAULT_PROFILES_FILE']).read_text(encoding='utf-8')
    assert '<type>SHM</type>' not in profile
    assert '<address>127.0.0.1</address>' in profile
    assert env['ROS_DISCOVERY_SERVER'] == '127.0.0.1:46883'


def test_selection_does_not_rely_on_trial_traffic():
    """选择必须是**纯函数式判据**（读内核标志），不能"发一条试试通没通"。

 原因（2026-11-04 实测踩坑）：`LOCALHOST` 在本机按拓扑「不可靠」而非「恒废」——
 1 pub↔1 sub 稳定零送达，而 1 sub↔N≥2 pub 偶能通（2/2、5–6/6）。任何"试探性探活"
 都可能探出"能通"的假象，从而选回不可靠的配置。故本模块只用可核验标志，不探流量。
    """
    src = (ROOT / 'scripts' / 'demo' / 'dds_transport.py').read_text(encoding='utf-8')
    for banned in ('rclpy', 'subprocess', 'socket', 'publish'):
        assert banned not in src, (
            '选择器不得依赖 %r：探活会在多进程拓扑下给出假阳性' % banned)


# --------------------------------------------------------------------------------------
# SHM segment 尺寸（2026-11-08 实测，用户裁定 Q33）
# --------------------------------------------------------------------------------------
def test_subnet_shm_points_at_a_profile_with_large_segment():
    """`subnet-shm` 必须注入 SHM profile，且 segment 足够装下大图像帧。

    为什么这条是硬判据：默认 SHM segment 太小会让**大消息**订阅吞吐崩到 0.4–1.5 Hz
    （实测 16.78 MB 帧 0.12 Hz），整条感知链卡死；而渲染/CPU 都不是瓶颈
    （RTF 1.00、GPU 16%、`ps %cpu` 约 1 核）。这不是"调优"，是**可用性**。
    """
    env = dds_transport.env_for(flags=FLAGS_NO_MC)
    assert 'FASTRTPS_DEFAULT_PROFILES_FILE' in env, (
        'subnet-shm 必须注入 FASTRTPS_DEFAULT_PROFILES_FILE；'
        '`segment_size` 只能通过 XML profile 设置，没有对应环境变量')
    path = env['FASTRTPS_DEFAULT_PROFILES_FILE']
    assert os.path.isfile(path), 'profile 文件必须真实存在（已落盘）：%r' % path
    text = open(path, encoding='utf-8').read()
    assert 'segment_size' in text, 'profile 必须设置 segment_size'
    # 2048² 深度帧 = 16.78 MB；segment 必须至少能装下一帧
    assert dds_transport.SHM_SEGMENT_MB >= 16, (
        'segment 至少 16 MB（2048² 深度帧 16.78 MB）；实测更小会崩到 0.4 Hz')


def test_shm_segment_size_has_measured_rationale():
    """segment 取值必须附实测依据（防止后来者随手改小）。"""
    src = (ROOT / 'scripts' / 'demo' / 'dds_transport.py').read_text(encoding='utf-8')
    assert '250' in src or '0.44' in src, (
        '必须记录实测症状（默认配置下大帧 0.44 Hz / 提升 250×），'
        '否则后人无法判断这个值能不能改')
    assert '16' in src and 'MB' in src


def test_localhost_policy_does_not_touch_profile():
    """原生 Linux（lo 有组播）走 localhost-udp，不得注入任何 profile —— 行为零漂移。"""
    env = dds_transport.env_for(flags=FLAGS_WITH_MC)
    assert 'FASTRTPS_DEFAULT_PROFILES_FILE' not in env, (
        'localhost-udp 不得注入 SHM profile：原生 Linux 的既有行为必须完全不变')


def test_apply_clears_stale_profile_and_discovery_server():
    """切回 localhost-udp/subnet-udp 时必须清理旧的 profile 与 Discovery Server 变量。"""
    target = {
        'FASTDDS_BUILTIN_TRANSPORTS': 'SHM',
        'FASTRTPS_DEFAULT_PROFILES_FILE': '/tmp/old.xml',
        'ROS_DISCOVERY_SERVER': '127.0.0.1:11811',
        'ROS_SUPER_CLIENT': 'TRUE',
    }
    dds_transport.apply(target, policy='localhost-udp')
    assert target == {'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}


def test_discovery_server_policy_emits_shm_and_loopback_udp_xml(tmp_path):
    """`discovery-server` 策略必须写出含 16MB SHM + 127.0.0.1 UDPv4 + px4_participant 的 XML。"""
    env = dds_transport.env_for(
        policy='discovery-server', tmpdir=str(tmp_path), discovery_port=11921, server_id=0)
    assert env['ROS_DISCOVERY_SERVER'] == '127.0.0.1:11921'
    assert env['ROS_SUPER_CLIENT'] == 'TRUE'
    assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] is None
    assert env['FASTDDS_BUILTIN_TRANSPORTS'] is None
    xml_path = env['FASTRTPS_DEFAULT_PROFILES_FILE']
    assert xml_path.startswith(str(tmp_path))
    assert os.path.isfile(xml_path)
    xml = open(xml_path, encoding='utf-8').read()
    assert '<type>SHM</type>' in xml
    assert '<segment_size>16777216</segment_size>' in xml
    assert '<address>127.0.0.1</address>' in xml
    assert '<port>11921</port>' in xml
    assert 'profile_name="px4_participant"' in xml
    assert '<discoveryProtocol>CLIENT</discoveryProtocol>' in xml
    assert dds_transport.discovery_server_guid_prefix(0) in xml


def test_discovery_export_is_private_and_shell_literal(tmp_path):
    import subprocess

    marker = tmp_path / 'wrong'
    value = f"127.0.0.1:11811; $(touch '{marker}')"
    assert dds_transport.write_debug_env(tmp_path, {}) is None
    path = dds_transport.write_debug_env(tmp_path, {'ROS_DISCOVERY_SERVER': value, 'ROS_DOMAIN_ID': '9'})
    assert path.parent.parent == tmp_path
    assert path.parent.stat().st_mode & 0o777 == 0o700
    assert path.stat().st_mode & 0o777 == 0o600
    observed = subprocess.check_output(
        ['bash', '-c', 'source "$1"; printf "%s\\n%s" "$ROS_DISCOVERY_SERVER" "$ROS_DOMAIN_ID"',
         'bash', str(path)], text=True)
    assert observed == value + '\n9'
    assert not marker.exists()


def test_parse_local_discovery_server():
    assert dds_transport.parse_local_discovery_server('127.0.0.1:11811') == ('127.0.0.1', 11811, 0)
    assert dds_transport.parse_local_discovery_server(';127.0.0.1:11812') == ('127.0.0.1', 11812, 1)
    assert dds_transport.parse_local_discovery_server('10.0.0.5:11811') is None
    assert dds_transport.parse_local_discovery_server('') is None


def test_shm_profile_path_isolates_per_tmpdir(tmp_path):
    d1 = tmp_path / 'w0'
    d2 = tmp_path / 'w1'
    d1.mkdir()
    d2.mkdir()
    p1 = dds_transport.shm_profile_path(str(d1))
    p2 = dds_transport.shm_profile_path(str(d2))
    assert p1 != p2
    assert os.path.isfile(p1) and os.path.isfile(p2)
