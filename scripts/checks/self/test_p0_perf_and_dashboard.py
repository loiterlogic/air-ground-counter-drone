"""P0-1 性能热点画像、硬件渲染自检、SDF 碰撞审计与网页工作台仪表盘离线单测。"""

from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
import sys
import threading
from urllib.error import HTTPError
from urllib.request import Request, urlopen

import pytest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'scripts' / 'lib'))
sys.path.insert(0, str(ROOT / 'scripts' / 'demo'))
sys.path.insert(0, str(ROOT / 'scripts' / 'checks'))
sys.path.insert(0, str(ROOT / 'scripts' / 'tools'))

import perf_profile as pp  # noqa: E402
import workbench as wb  # noqa: E402
import workbench_status as ws  # noqa: E402


# --------------------------------------------------------------------------------------
# 1. 硬件渲染自检（llvmpipe 强制拦检）
# --------------------------------------------------------------------------------------

def test_software_renderer_detection():
    assert pp.is_software_renderer('llvmpipe (LLVM 20.1.2, 256 bits)')
    assert pp.is_software_renderer('softpipe')
    assert pp.is_software_renderer('Mesa OffScreen')
    assert not pp.is_software_renderer('NVIDIA GeForce RTX 4060 Laptop GPU/PCIe/SSE2')
    assert not pp.is_software_renderer('D3D12 (NVIDIA GeForce RTX 4060)')


def test_render_accel_blocks_llvmpipe_unless_explicitly_allowed():
    def fake_cmd(argv, env=None, timeout=5.0):
        if 'glxinfo' in argv[0]:
            return 0, 'direct rendering: Yes\nOpenGL renderer string: llvmpipe (LLVM 20.1.2)\n', ''
        return 1, '', ''

    res = pp.probe_render_accel(
        want_gui=True,
        allow_software=False,
        gui_render_backend='auto',
        env={'DISPLAY': ':0'},
        run_cmd=fake_cmd,
        which_fn=lambda n: '/usr/bin/' + n if n == 'glxinfo' else None,
    )
    assert res['status'] == pp.FAIL
    assert res['data']['is_software'] is True
    assert 'llvmpipe' in res['detail']

    # 显式允许（--gui-render-backend software）时降级为 WARN，不再阻断。
    res_allowed = pp.probe_render_accel(
        want_gui=True,
        allow_software=False,
        gui_render_backend='software',
        env={'DISPLAY': ':0'},
        run_cmd=fake_cmd,
        which_fn=lambda n: '/usr/bin/' + n if n == 'glxinfo' else None,
    )
    assert res_allowed['status'] == pp.WARN
    assert res_allowed['data']['allow_software'] is True


def test_render_accel_passes_on_hardware_gpu():
    def fake_cmd(argv, env=None, timeout=5.0):
        if 'glxinfo' in argv[0]:
            return 0, 'direct rendering: Yes\nOpenGL renderer string: NVIDIA GeForce RTX 4060\n', ''
        if 'eglinfo' in argv[0]:
            return 2, 'EGL vendor string: NVIDIA\nOpenGL core profile renderer: NVIDIA GeForce RTX 4060\n', ''
        return 1, '', ''

    res = pp.probe_render_accel(
        want_gui=True,
        allow_software=False,
        gui_render_backend='auto',
        env={'DISPLAY': ':1'},
        run_cmd=fake_cmd,
        which_fn=lambda n: '/usr/bin/' + n,
    )
    assert res['status'] == pp.OK
    assert res['data']['is_software'] is False
    assert 'GLX+EGL' in res['detail']


# --------------------------------------------------------------------------------------
# 2. /dev/shm 与 /sys/class/net/lo/flags 探测
# --------------------------------------------------------------------------------------

def test_lo_flags_parsing(tmp_path):
    p = tmp_path / 'flags'
    p.write_text('0x9\n', encoding='utf-8')
    res = pp.probe_lo_flags(path=str(p))
    assert res['status'] == pp.OK
    assert res['data']['multicast'] is False
    assert res['data']['recommended_policy'] == 'subnet-shm'

    p.write_text('0x1049\n', encoding='utf-8')
    res2 = pp.probe_lo_flags(path=str(p))
    assert res2['status'] == pp.OK
    assert res2['data']['multicast'] is True
    assert res2['data']['recommended_policy'] == 'localhost-udp'

    p.write_text('0x0\n', encoding='utf-8')
    res3 = pp.probe_lo_flags(path=str(p))
    assert res3['status'] == pp.FAIL


def test_shm_probe_thresholds(tmp_path, monkeypatch):
    class _Stat:
        def __init__(self, total_mb, free_mb):
            self.f_frsize = 4096
            self.f_blocks = int(total_mb * 1024 * 1024 // 4096)
            self.f_bavail = int(free_mb * 1024 * 1024 // 4096)

    monkeypatch.setattr(os, 'statvfs', lambda _p: _Stat(4096, 256))
    assert pp.probe_shm(path=str(tmp_path))['status'] == pp.FAIL

    monkeypatch.setattr(os, 'statvfs', lambda _p: _Stat(4096, 768))
    assert pp.probe_shm(path=str(tmp_path))['status'] == pp.WARN

    monkeypatch.setattr(os, 'statvfs', lambda _p: _Stat(4096, 3000))
    assert pp.probe_shm(path=str(tmp_path))['status'] == pp.OK


# --------------------------------------------------------------------------------------
# 3. agc_world.sdf 物理碰撞审计（纯装饰地表层不得挂 collision）
# --------------------------------------------------------------------------------------

def test_real_agc_world_has_zero_decorative_ground_collisions():
    world_sdf = ROOT / 'src' / 'agc_sim' / 'worlds' / 'agc_world.sdf'
    res = pp.audit_world_physics(world_sdf)
    assert res['status'] == pp.OK, res['detail']
    assert res['data']['ground_plane_collisions'] == 1
    assert res['data']['decor_collision_count'] == 0
    assert res['data']['decor_models'] == 38

    # 提前清掉硬编码绝对路径：agc_world.sdf 不得含 /home/ 绝对路径，贴图统一走 package://agc_sim URI
    world_text = world_sdf.read_text(encoding='utf-8')
    assert '/home/' not in world_text
    assert 'package://agc_sim/materials/albedo/concrete_ground.png' in world_text
    assert 'package://agc_sim/materials/albedo/asphalt.png' in world_text
    assert 'package://agc_sim/materials/albedo/apron_concrete.png' in world_text


def test_world_physics_audit_flags_decorative_collision(tmp_path):
    sdf = tmp_path / 'bad_world.sdf'
    sdf.write_text(
        '<sdf version="1.8"><world name="w">'
        '<physics name="p" type="dart"><max_step_size>0.004</max_step_size>'
        '<real_time_update_rate>250</real_time_update_rate></physics>'
        '<model name="ground_plane"><link name="l"><collision name="c">'
        '<geometry><plane><normal>0 0 1</normal></plane></geometry></collision></link></model>'
        '<model name="road_ring_w"><link name="l"><collision name="c">'
        '<geometry><box><size>1 1 0.01</size></box></geometry></collision></link></model>'
        '</world></sdf>',
        encoding='utf-8',
    )
    res = pp.audit_world_physics(sdf)
    assert res['status'] == pp.FAIL
    assert res['data']['decor_collision_count'] == 1


# --------------------------------------------------------------------------------------
# 4. 进程画像、gz stats 解析、Clock RTF 与 DDS 带宽纯核
# --------------------------------------------------------------------------------------

def test_process_classification_and_delta_cpu(tmp_path):
    def write_proc(pid, comm, cmdline, ticks, rss_kb):
        d = tmp_path / str(pid)
        d.mkdir(exist_ok=True)
        (d / 'cmdline').write_bytes(cmdline.encode() + b'\x00')
        # 11 dummy fields before utime(12th after state), stime(13th)
        stat = f'{pid} ({comm}) S ' + ' '.join(['0'] * 10) + f' {ticks} 0 0 0'
        (d / 'stat').write_text(stat, encoding='utf-8')
        (d / 'status').write_text(f'Name:\t{comm}\nVmRSS:\t{rss_kb} kB\n', encoding='utf-8')

    t = [100.0]
    write_proc(101, 'ruby', 'ruby /usr/bin/gz sim -s -r agc_world.sdf', 100, 204800)
    write_proc(102, 'px4', '/home/chen/AGC/toolchain/PX4-Autopilot/build/px4_sitl_default/bin/px4 -i 0', 50, 51200)
    write_proc(103, 'px4', '/home/chen/AGC/toolchain/PX4-Autopilot/build/px4_sitl_default/bin/px4 -i 1', 50, 51200)
    write_proc(104, 'map_adapter', '/home/chen/AGC/install/agc_perception/lib/agc_perception/map_adapter', 20, 102400)

    prof = pp.ProcessProfiler(proc_root=str(tmp_path), clk_tck=100.0, clock_fn=lambda: t[0])
    s1 = prof.sample()
    assert s1['cpu_ready'] is False
    assert s1['totals']['count'] == 4

    t[0] = 101.0
    write_proc(101, 'ruby', 'ruby /usr/bin/gz sim -s -r agc_world.sdf', 250, 204800)  # +150 ticks -> 150%
    write_proc(102, 'px4', '/home/chen/AGC/toolchain/PX4-Autopilot/build/px4_sitl_default/bin/px4 -i 0', 70, 51200)
    write_proc(103, 'px4', '/home/chen/AGC/toolchain/PX4-Autopilot/build/px4_sitl_default/bin/px4 -i 1', 80, 51200)
    write_proc(104, 'map_adapter', '/home/chen/AGC/install/agc_perception/lib/agc_perception/map_adapter', 45, 102400)

    s2 = prof.sample()
    assert s2['cpu_ready'] is True
    by = {r['key']: r for r in s2['processes']}
    assert by['gz_server']['cpu_pct'] == pytest.approx(150.0)
    assert by['gz_server']['rss_mb'] == pytest.approx(200.0)
    assert by['px4']['count'] == 2
    assert by['px4']['cpu_pct'] == pytest.approx(50.0)
    assert by['map_adapter']['cpu_pct'] == pytest.approx(25.0)
    assert s2['totals']['cpu_pct'] == pytest.approx(225.0)


def test_parse_gz_stats_and_clock_rtf_reset():
    sample = """
    sim_time { sec: 42 nsec: 500000000 }
    real_time { sec: 50 nsec: 0 }
    step_size { sec: 0 nsec: 4000000 }
    iterations: 10625
    real_time_factor: 0.85
    paused: false
    """
    parsed = pp.parse_gz_stats_text(sample)
    assert parsed['real_time_factor'] == pytest.approx(0.85)
    assert parsed['sim_time_s'] == pytest.approx(42.5)
    assert parsed['iterations'] == 10625
    assert parsed['paused'] is False

    tracker = pp.ClockRtfTracker(window_s=2.0)
    tracker.update(10.0, wall_s=100.0)
    tracker.update(10.8, wall_s=101.0)
    assert tracker.snapshot(now_s=101.0)['rtf'] == pytest.approx(0.8)
    # 仿真热复位导致时间回退，窗口重置不吐负值。
    tracker.update(0.2, wall_s=101.5)
    assert tracker.snapshot(now_s=101.5)['rtf'] is None


def test_dds_bandwidth_meter_and_baseline_loader(tmp_path):
    meter = pp.DdsBandwidthMeter(window_s=2.0)
    one_mb = 1024 * 1024
    meter.record_bytes('/agc/air/nadir/depth', one_mb, now_s=10.0)
    meter.record_bytes('/agc/air/nadir/depth', one_mb, now_s=11.0)
    meter.record_bytes('/agc/map', 512 * 1024, now_s=11.0)
    snap = meter.snapshot(now_s=11.0)
    by = {t['topic']: t for t in snap['topics']}
    assert by['/agc/air/nadir/depth']['mb_s'] == pytest.approx(2.0)
    assert by['/agc/air/nadir/depth']['hz'] == pytest.approx(2.0)
    assert by['/agc/map']['total_mb'] == pytest.approx(0.5)
    assert snap['total_mb_s'] > 2.0

    bdir = tmp_path / 'experiments' / 'perf-baseline' / '20261129-150000'
    bdir.mkdir(parents=True)
    (bdir / 'baseline.json').write_text(json.dumps({
        'captured_at': '2026-11-29T15:00:00+0800',
        'host': 'test-host',
        'preflight': {'ok': True},
        'entries': [{'scenario': 's08', 'mode': 'headless', 'status': 'ok', 'rtf_mean': 0.92}],
    }), encoding='utf-8')
    loaded = pp.load_perf_baselines(tmp_path)
    assert len(loaded) == 1
    assert loaded[0]['entries'][0]['rtf_mean'] == pytest.approx(0.92)


# --------------------------------------------------------------------------------------
# 5. perf_baseline --dry-run 与 网页工作台仪表盘接口 / HTML 契约
# --------------------------------------------------------------------------------------

def test_perf_baseline_dry_run_writes_artifacts(tmp_path):
    import perf_baseline as pb
    # 校验 no_lidar / no_sensors 消融不再混杂 --entities air（保持整套地面栈，仅关 GPU LiDAR）
    assert '--entities' not in pb.ABLATION_SPECS['no_lidar']['extra_args']
    assert '--no-car-lidar' in pb.ABLATION_SPECS['no_lidar']['extra_args']
    assert '--entities' not in pb.ABLATION_SPECS['no_sensors']['extra_args']
    assert '--no-car-lidar' in pb.ABLATION_SPECS['no_sensors']['extra_args']
    assert 'gz_agc_x500' in pb.ABLATION_SPECS['no_sensors']['extra_args']

    out_dir = tmp_path / 'run1'
    rc = pb.main(['--dry-run', '--scenarios', 'dense_map,s08', '--modes', 'headless',
                  '--out-dir', str(out_dir)])
    assert rc == 0
    doc = json.loads((out_dir / 'baseline.json').read_text(encoding='utf-8'))
    assert len(doc['entries']) == 2
    if os.environ.get('AGC_LIGHTWEIGHT_VERIFY') == '1':
        pytest.skip('lightweight 容器未保留 Git 历史，无法核证 commit 归因')
    assert doc['git']['commit']
    assert (out_dir / 'summary.md').is_file()


def test_node_timing_meter_and_perf_hotspot_helpers(tmp_path):
    meter = pp.NodeTimingMeter()
    for val in (1.0, 2.0, 3.0, 4.0, 25.0):
        st = 'BUDGET_EXCEEDED' if val > 20.0 else 'PASS'
        meter.record_safety_status(json.dumps({'state': st, 'budget_ms': val}))
    for val in (10.0, 12.0, 15.0, 40.0):
        meter.record_nadir_timing(json.dumps({
            'frame_status': 'published',
            'frame_wall_ms': val,
            'footprint_points': 160000,
            'raw_pixels': 1327104,
        }))
    snap = meter.snapshot()
    sf = snap['ground_safety_filter']
    assert sf['budget_ms']['n'] == 5
    assert sf['budget_ms']['p50'] == pytest.approx(3.0)
    assert sf['budget_ms']['p99'] == pytest.approx(25.0)
    assert sf['budget_exceeded_count'] == 1
    nd = snap['nadir_projection']
    assert nd['frame_wall_ms']['n'] == 4
    assert nd['frame_wall_ms']['max'] == pytest.approx(40.0)
    assert nd['footprint_points_mean'] == pytest.approx(160000.0)

    # perf report & folded stacks 解析
    rep = (
        "  24.50%  ground_safety_f  ground_safety_filter  [.] sweepLidarPoints\n"
        "  12.10%  gz               libgz-physics7.so     [.] dartStep\n"
    )
    top = pp.parse_perf_report_top(rep)
    assert len(top) == 2
    assert top[0]['symbol'] == 'sweepLidarPoints'
    assert top[0]['overhead_pct'] == pytest.approx(24.5)

    folded = pp.fold_perf_script(
        "safety 1234 10.0: 1 cycles:\n"
        "\t7f001 leaf_fn+0x10 (/bin/x)\n"
        "\t7f002 root_fn+0x20 (/bin/x)\n\n"
    )
    assert 'safety;root_fn;leaf_fn 1' in folded

    # paranoid=4 时如实回报受限状态，不越权
    pfile = tmp_path / 'paranoid'
    pfile.write_text('4\n', encoding='utf-8')
    blocked = pp.capture_perf_hotspots(
        {'gz_server': [123]}, 5, tmp_path / 'perf_out',
        which_fn=lambda _: '/usr/bin/perf',
        paranoid_path=str(pfile),
    )
    # 非特权用户才受 paranoid 限制；以 root 运行（如容器验证镜像）时该分支本就不该触发。
    if os.geteuid() == 0:
        assert blocked['status'] != 'blocked_by_perf_event_paranoid'
    else:
        assert blocked['status'] == 'blocked_by_perf_event_paranoid'
        assert blocked['perf_event_paranoid'] == 4


def test_workbench_dashboard_http_and_ui_contract(tmp_path):
    html = (ROOT / 'workbench_ui' / 'index.html').read_text(encoding='utf-8')
    assert 'id="perf-dashboard"' in html
    for view in ('preflight', 'processes', 'dds', 'baselines'):
        assert f'data-dash-view="{view}"' in html
        assert f'data-dash-panel="{view}"' in html

    # WorkbenchStatus 写入的 status.json 含 perf 块且保留既有字段
    status_path = tmp_path / 'status.json'
    st = ws.WorkbenchStatus(str(status_path), {'run_dir': str(tmp_path), 'run_id': 'r1',
                                               'entities': 'all', 'headless': True})
    st.publish('running')
    published = json.loads(status_path.read_text(encoding='utf-8'))
    assert 'perf' in published
    assert set(published['perf']) == {'clock', 'processes', 'dds', 'renderer'}

    # 启动临时 HTTP 服务校验 /api/dashboard 与 CSRF 保护
    app = wb.Workbench(tmp_path)
    server = ThreadingHTTPServer(('127.0.0.1', 0), wb.Handler)
    server.workbench = app
    port = server.server_port
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        with urlopen(f'http://127.0.0.1:{port}/api/dashboard', timeout=5) as resp:
            assert resp.status == 200
            data = json.loads(resp.read().decode('utf-8'))
        assert 'preflight' in data and 'perf' in data and 'baselines' in data
        assert 'checks' in data['preflight']

        # POST /api/dashboard/refresh 无 Origin 必须 403
        req_bad = Request(
            f'http://127.0.0.1:{port}/api/dashboard/refresh',
            data=b'{}',
            headers={'Content-Type': 'application/json'},
            method='POST',
        )
        with pytest.raises(HTTPError) as exc:
            urlopen(req_bad, timeout=5)
        assert exc.value.code == 403

        # 带合法 Origin 必须 200
        req_ok = Request(
            f'http://127.0.0.1:{port}/api/dashboard/refresh',
            data=b'{}',
            headers={
                'Content-Type': 'application/json',
                'Origin': f'http://127.0.0.1:{port}',
            },
            method='POST',
        )
        with urlopen(req_ok, timeout=5) as resp:
            assert resp.status == 200
            refreshed = json.loads(resp.read().decode('utf-8'))
        assert refreshed['preflight']['schema'] == 'agc-p0-preflight-v1'
    finally:
        server.shutdown()
        server.server_close()
