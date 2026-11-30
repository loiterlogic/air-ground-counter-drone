"""下视传感器、桥接、机型解析与在线数据来源的静态契约。"""

from __future__ import annotations

import importlib.util
import math
import os
import re
import shlex
from functools import lru_cache
from pathlib import Path
from xml.etree import ElementTree

import pytest
import xacro
import yaml

ROOT = Path(__file__).resolve().parents[3]

SIM_SHARE = ROOT / 'src' / 'agc_sim'
WORLD_LAUNCH = SIM_SHARE / 'launch' / 'world_bringup.launch.py'
WORLD_SDF = SIM_SHARE / 'worlds' / 'agc_world.sdf'
MODEL_DIR = SIM_SHARE / 'models' / 'agc_x500_nadir'
MODEL_SDF = MODEL_DIR / 'model.sdf.xacro'
MODEL_CONFIG = MODEL_DIR / 'model.config'
BRIDGE = ROOT / 'src' / 'agc_sim' / 'config' / 'bridge.yaml'
W6_LAUNCH = ROOT / 'src' / 'agc_task' / 'launch' / 'main.launch.py'
AIR_LAUNCH = ROOT / 'src' / 'agc_air' / 'launch' / 'air_bringup.launch.py'
PX4_AIRFRAMES = (ROOT / 'toolchain' / 'PX4-Autopilot' / 'ROMFS' / 'px4fmu_common'
                 / 'init.d-posix' / 'airframes')

MODEL_NAME = 'agc_x500_nadir'
SIM_MODEL = 'gz_' + MODEL_NAME
# rgbd_camera 在 <topic> 后**加后缀**（2026-11-08 实测；旧 camera 是直接用 <topic>）。
GZ_RGBD_BASE = '/agc/air/nadir'
GZ_IMAGE_TOPIC = GZ_RGBD_BASE + '/image'
GZ_DEPTH_TOPIC = GZ_RGBD_BASE + '/depth_image'
GZ_INFO_TOPIC = GZ_RGBD_BASE + '/camera_info'
ROS_IMAGE_TOPIC = '/agc/air/nadir/image_raw'
ROS_DEPTH_TOPIC = '/agc/air/nadir/depth'
ROS_INFO_TOPIC = '/agc/air/nadir/camera_info'
GZ_SEG_TOPIC = '/agc/air/nadir/seg'
ROS_SEG_LABELS_TOPIC = GZ_SEG_TOPIC + '/labels_map'
ROS_SEG_INFO_TOPIC = GZ_SEG_TOPIC + '/camera_info'

PITCH_TOL = 1e-3          # 裁定 1：数值断言容差
AXIS_Z_TOL = 1e-2         # 裁定 1：语义断言容差
EXPECTED_PITCH = 1.5708   # 90° 的**下俯量**；SDF 字段值为 +1.5708（ADR-0035）


def _read(p: Path) -> str:
    return p.read_text(encoding='utf-8')


@lru_cache
def _nadir_sdf(**mappings) -> str:
    return xacro.process_file(str(MODEL_SDF), mappings=mappings).toxml()


def _strip_comments(sdf: str) -> str:
    """去掉 XML 注释后再做结构断言。

 **为什么必须去注释**：本模型的注释里**逐字**解释了"往 include merge 里塞 <link> 会被静默丢弃"
 这类坑，注释文本本身含 `<link>` / `<include merge="true">` 字样。若直接对原文跑正则，
 断言会被自己的说明文字绊倒（实测：本文件第一版就是这么红的）。
 注释是给人看的证据，不是 SDF 结构；结构断言必须在去注释后的文本上做。
    """
    return re.sub(r'<!--.*?-->', '', sdf, flags=re.S)


def _sensor_block(sdf: str, sensor_type: str = 'depth_camera') -> str:
    """取指定类型的传感器 XML。"""
    m = re.search(
        r'<sensor\b[^>]*type\s*=\s*"%s"[^>]*>(.*?)</sensor>' % re.escape(sensor_type),
        sdf, re.S)
    assert m, '模型里找不到 type="%s" 的 sensor' % sensor_type
    return m.group(0)


def _pose_of(text: str) -> list[float]:
    m = re.search(r'<pose\b[^>]*>(.*?)</pose>', text, re.S)
    assert m, '找不到 <pose>'
    vals = [float(v) for v in m.group(1).split()]
    assert len(vals) == 6, '<pose> 必须是 6 个数，实际 %r' % (vals,)
    return vals


def _effective_axis_z(pitch: float) -> float:
    """R_y(pitch) · x̂ 的 z 分量。光轴在传感器系为 +X（PX4 mono_cam / OakD-Lite 零位=前视）。"""
    return -math.sin(pitch)


# --------------------------------------------------------------------------------------
# 1. 默认机型即带相机（2026-11-08 用户裁定：相机是平台基本能力）
# --------------------------------------------------------------------------------------
def test_default_model_has_nadir_camera():
    from agc_task.composition import resolve_fidelity_preset

    assert resolve_fidelity_preset(backend='full')['px4_sim_model'] == SIM_MODEL
    m = re.search(r"DeclareLaunchArgument\(\s*['\"]px4_sim_model['\"]\s*,\s*"
                  r"default_value\s*=\s*['\"]([^'\"]+)['\"]", _read(AIR_LAUNCH))
    assert m and m.group(1) == SIM_MODEL
    sensors = ElementTree.fromstring(_nadir_sdf()).findall('.//sensor')
    assert [(sensor.get('type'), sensor.findtext('update_rate')) for sensor in sensors] == [
        ('depth_camera', '6')]
    assert sensors[0].findtext('camera/image/width') == '768'
    assert sensors[0].findtext('camera/image/height') == '768'


@pytest.mark.parametrize(('has_nadir', 'has_car_lidar'), [(False, True), (True, False)])
def test_512_requires_a_spawned_car_with_lidar(has_nadir, has_car_lidar):
    from agc_task.composition import fidelity_profile

    with pytest.raises(ValueError, match='512.*3D LiDAR'):
        fidelity_profile('-s', has_nadir=has_nadir, has_car_lidar=has_car_lidar,
                         nadir_resolution='512')


@pytest.mark.parametrize('bad_rate', ['0', '-1', 'nan', 'inf', 'garbage'])
def test_invalid_camera_rate_is_rejected(bad_rate):
    from agc_task.composition import fidelity_profile

    with pytest.raises(ValueError, match='有限正数'):
        fidelity_profile('-s', has_nadir=True, has_car_lidar=True,
                         nadir_update_rate_hz=bad_rate)


@pytest.mark.parametrize(('preset', 'expected'), [
    (None, ('lightweight', False, False, 'realtime', True, 'depth', 768, 6.0,
            True, 'unclassified')),
    ('minimal_ground', ('lightweight', True, False, 'realtime', False, 'depth', 768, 6.0,
                        False, 'non_acceptance')),
    ('train_headless', ('full', True, False, 'lockstep_sync', True, 'depth', 768, 6.0,
                        False, 'headless_stats_unverified')),
    ('accept_gui', ('full', False, False, 'realtime', True, 'depth', 768, 6.0,
                    True, 'acceptance_candidate')),
    ('eval_headless', ('full', True, False, 'realtime', True, 'depth', 768, 6.0,
                       True, 'headless_stats_unverified')),
])
def test_preset_resolves_configuration_without_authorizing_acceptance(preset, expected):
    from agc_task.composition import resolve_fidelity_preset

    fields = ('backend', 'headless', 'viz', 'step_mode', 'car_enable_lidar', 'nadir_camera_type',
              'nadir_resolution', 'nadir_update_rate_hz', 'enable_shadows', 'acceptance_tier')
    profile = resolve_fidelity_preset(preset)
    assert tuple(profile[name] for name in fields) == expected
    assert profile['fidelity_preset'] == (preset or 'legacy')


def test_eval_gui_pair_keeps_the_same_simulation_configuration():
    from agc_sim.render_fidelity import FIDELITY_PRESETS, resolve_fidelity_preset

    assert FIDELITY_PRESETS == ('accept_gui', 'eval_headless', 'train_headless')
    gui = resolve_fidelity_preset('accept_gui')
    headless = resolve_fidelity_preset('eval_headless')
    assert {k for k in gui if gui[k] != headless[k]} == {
        'fidelity_preset', 'acceptance_tier', 'headless', 'visualize_nadir'}
    assert resolve_fidelity_preset('accept_gui', headless=True)['viz'] is False
    assert resolve_fidelity_preset('eval_headless', headless=False)['viz'] is False
    train = resolve_fidelity_preset('train_headless', car_enable_lidar=False)
    assert (train['nadir_resolution'], train['car_enable_lidar']) == (768, False)


def test_explicit_preset_overrides_are_effective_but_not_acceptance():
    from agc_task.composition import resolve_fidelity_preset

    profile = resolve_fidelity_preset('accept_gui', gz_args='--server-only --headless-rendering',
                                      viz=False, step_mode='lockstep_sync',
                                      car_enable_lidar='false', nadir_resolution='768',
                                      nadir_camera_type='depth', nadir_update_rate_hz='7.3',
                                      enable_nadir_seg='true', enable_shadows='auto')
    assert profile['acceptance_tier'] == 'non_acceptance'
    assert profile['headless'] and not profile['viz'] and not profile['visualize_nadir']
    assert not profile['car_enable_lidar'] and not profile['enable_shadows']
    assert profile['step_mode'] == 'lockstep_sync'
    assert (profile['nadir_resolution'], profile['nadir_update_rate_hz']) == (768, 7.3)
    assert profile['enable_nadir_seg']


@pytest.mark.parametrize(('preset', 'overrides', 'error'), [
    ('fast_coop', {}, '只读'),
    ('other', {}, '未知 fidelity_preset'),
    ('train_headless', {'nadir_resolution': '512', 'car_enable_lidar': 'false'}, '512.*LiDAR'),
    ('train_headless', {'nadir_resolution': '512', 'entities': 'air'}, '512.*LiDAR'),
    ('train_headless', {'nadir_resolution': '512', 'px4_sim_model': 'gz_agc_x500'}, '512.*LiDAR'),
    ('train_headless', {'gz_args': '-s -r'}, '--headless-rendering'),
    ('eval_headless', {'gz_args': '-s -r'}, '--headless-rendering'),
    ('accept_gui', {'enable_nadir_seg': 'yes'}, 'enable_nadir_seg'),
    ('accept_gui', {'step_mode': 'rt'}, 'step_mode'),
    ('accept_gui', {'gz_args': '-g'}, '仿真服务端'),
])
def test_rejects_invalid_effective_fidelity(preset, overrides, error):
    from agc_task.composition import resolve_fidelity_preset

    with pytest.raises(ValueError, match=error):
        resolve_fidelity_preset(preset, **overrides)


@pytest.mark.parametrize(('gz_args', 'shadows', 'visualize'), [
    ('-s -r', 'false', 'false'), ('-r', 'true', 'true'),
])
def test_world_launch_stages_selected_rendering_without_changing_collisions(
        gz_args, shadows, visualize, monkeypatch):
    from launch import LaunchContext
    from launch.actions import AppendEnvironmentVariable, ExecuteProcess, IncludeLaunchDescription

    spec = importlib.util.spec_from_file_location('agc_test_world_rendering', WORLD_LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setenv('GZ_SIM_RESOURCE_PATH', '/keep/installed/models')
    context = LaunchContext()
    context.launch_configurations.update(
        gz_args=gz_args, world_obstacles='auto', world_map='empty_field',
        step_mode='realtime', start_paused='auto', sim_rtf='auto', gui_render_backend='auto',
        nadir_model_active='true', nadir_resolution='512', spawn_car='true', car_enable_lidar='true')
    actions = module._make_gz_sim(
        str(WORLD_SDF), '/unused/gz_sim.launch.py', str(SIM_SHARE),
        lambda _: ExecuteProcess(cmd=['unused']),
    ).execute(context)
    model_path = next(x for x in actions if isinstance(x, AppendEnvironmentVariable))
    model_path.execute(context)
    resource_dir, fallback = context.environment['GZ_SIM_RESOURCE_PATH'].split(os.pathsep, 1)
    assert fallback == '/keep/installed/models'
    model = ElementTree.parse(Path(resource_dir) / MODEL_NAME / 'model.sdf')
    sensor = model.find('.//sensor')
    assert sensor.get('type') == 'depth_camera'
    assert sensor.findtext('camera/image/width') == sensor.findtext('camera/image/height') == '512'
    assert sensor.findtext('visualize') == visualize
    assert model.find(".//sensor[@type='segmentation']") is None

    server = next(x for x in actions[-3].get_sub_entities()
                  if isinstance(x, IncludeLaunchDescription))
    world_file = shlex.split(dict(server.launch_arguments)['gz_args'])[-1]
    original = ElementTree.parse(WORLD_SDF)
    world = ElementTree.parse(world_file)
    assert world.findtext("./world/light[@name='sun']/cast_shadows") == shadows
    assert world.findtext('./world/scene/shadows') == shadows
    for path in ('./world/physics', './/collision'):
        assert [ElementTree.tostring(x) for x in world.findall(path)] == [
            ElementTree.tostring(x) for x in original.findall(path)]


def test_stock_x500_model_has_no_camera():
    """PX4 官方 x500/x500_base 里确实没有相机传感器。

  2026-11-08 起默认机型已是本仓 `gz_agc_x500_nadir`，本条不再是"默认臂依据"，
  而是**显式换回官方机型时无相机**的事实依据（换回后感知链无输入，属降级运行）。
  """
    models = ROOT / 'toolchain' / 'PX4-Autopilot' / 'Tools' / 'simulation' / 'gz' / 'models'
    if not models.is_dir():
        import pytest
        pytest.skip('本机无 PX4 gz 模型库（toolchain 未检出）')
    for name in ('x500', 'x500_base'):
        f = models / name / 'model.sdf'
        assert f.is_file(), '缺少 PX4 官方模型 %s' % f
        assert 'type="camera"' not in _read(f) and "type='camera'" not in _read(f), (
            'PX4 官方 %s 不应含相机传感器（显式换官方机型时无相机的事实依据）' % name)


# --------------------------------------------------------------------------------------
# 2. 模型资产
# --------------------------------------------------------------------------------------
def test_model_assets_exist_and_name_matches():
    assert MODEL_CONFIG.is_file(), '缺少 model.config'
    assert MODEL_SDF.is_file(), '缺少 model.sdf'
    cfg = _read(MODEL_CONFIG)
    m = re.search(r'<name>\s*([^<\s]+)\s*</name>', cfg)
    assert m and m.group(1) == MODEL_NAME, (
        'model.config 的 <name> 必须是 %s（gz 按目录名+config 解析），实际 %r'
        % (MODEL_NAME, m and m.group(1)))
    sdf = _strip_comments(_nadir_sdf())
    m = re.search(r'<model\s+name\s*=\s*["\']([^"\']+)["\']', sdf)
    assert m and m.group(1) == MODEL_NAME, (
        '<model name> 必须是 %s —— 实体名由 GZBridge 取 `-m` 的模型名+实例号'
        '（= %s_0），与 SDF 里的 name 不一致会让 IMU/odom 话题对不上而永不 arm'
        % (MODEL_NAME, MODEL_NAME))


def test_depth_sensor_is_mounted_on_own_link():
    sdf = _strip_comments(_nadir_sdf())
    # 相机必须在**独立 link** 上，且该 link 用 fixed joint 连到 base_link
    assert '<link name="nadir_cam_link">' in sdf, '相机应挂在独立 link nadir_cam_link 上'
    m = re.search(r'<joint\s+name\s*=\s*["\'][^"\']+["\']\s+type\s*=\s*["\']fixed["\']\s*>(.*?)</joint>',
                  sdf, re.S)
    assert m, '缺少 fixed joint'
    j = m.group(1)
    assert '<parent>base_link</parent>' in j, 'fixed joint 的 parent 必须是 base_link'
    assert '<child>nadir_cam_link</child>' in j, 'fixed joint 的 child 必须是 nadir_cam_link'
    # 相机 link 不得带 collision（不参与物理求解）
    link_m = re.search(r'<link\s+name\s*=\s*["\']nadir_cam_link["\']\s*>(.*?)</link>', sdf, re.S)
    assert link_m, '找不到 nadir_cam_link 的 link 段'
    assert '<collision' not in link_m.group(1), (
        'nadir_cam_link 不得含 <collision>（会改变接触/测距物理）')
    # merge include 里**不得**塞 link（sdformat 会静默丢弃）
    inc = re.search(r'<include\b[^>]*merge\s*=\s*["\']true["\'][^>]*>(.*?)</include>', sdf, re.S)
    assert inc, '缺少 include merge="true"'
    assert '<link' not in inc.group(1), (
        'include merge 的子元素只允许 uri/pose/plugin/name/static/placement_frame；'
        '塞 <link> 会被 sdformat **静默丢弃**（展开后 hl 不增加）')


# --------------------------------------------------------------------------------------
# 3. 相机朝向（裁定 1：数值 + 语义 双断言）
# --------------------------------------------------------------------------------------
def test_camera_pitch_is_plus_90_degrees():
    sdf = _strip_comments(_nadir_sdf())
    pose = _pose_of(_sensor_block(sdf))
    pitch = pose[4]
    assert abs(pitch - EXPECTED_PITCH) <= PITCH_TOL, (
        '相机 pitch 必须是 +%.4f rad（90° 下俯量；SDF 字段为正），实际 %.6f。'
        'θ=−90° 会让光轴变成 (0,0,+1) —— 拍天空' % (EXPECTED_PITCH, pitch))


def test_camera_effective_optical_axis_points_down():
    sdf = _strip_comments(_nadir_sdf())
    pitch = _pose_of(_sensor_block(sdf))[4]
    z = _effective_axis_z(pitch)
    assert abs(z - (-1.0)) <= AXIS_Z_TOL, (
        '有效光轴 z 分量应 ≈ −1（正下方），实际 %.6f（pitch=%.6f）' % (z, pitch))


# --------------------------------------------------------------------------------------
# 4. 话题名与桥逐字一致
# --------------------------------------------------------------------------------------
def _bridge_entries():
    data = yaml.safe_load(_read(BRIDGE)) or []
    return {(e.get('ros_topic_name'), e.get('gz_topic_name')): e for e in data}


@pytest.mark.parametrize('camera_type', ['depth', 'rgbd'])
def test_sdf_topics_match_bridge_verbatim(camera_type):
    # Harmonic DepthCameraSensor advertises Topic() directly; RGBD appends /depth_image.
    sensor = ElementTree.fromstring(_nadir_sdf(nadir_camera_type=camera_type)).find('.//sensor')
    assert sensor.get('type') == {'depth': 'depth_camera', 'rgbd': 'rgbd_camera'}[camera_type]
    topic = sensor.findtext('topic')
    gz_depth = topic if camera_type == 'depth' else topic + '/depth_image'
    gz_info = sensor.findtext('camera/camera_info_topic')
    assert (gz_depth, gz_info) == (GZ_DEPTH_TOPIC, GZ_INFO_TOPIC)
    entries = _bridge_entries()
    assert (ROS_DEPTH_TOPIC, gz_depth) in entries
    assert (ROS_INFO_TOPIC, gz_info) in entries
    for forbidden in (ROS_IMAGE_TOPIC, GZ_IMAGE_TOPIC, GZ_RGBD_BASE + '/points'):
        assert not any(forbidden in pair for pair in entries)

    info = entries[(ROS_INFO_TOPIC, gz_info)]
    depth = entries[(ROS_DEPTH_TOPIC, gz_depth)]
    for e, ros_t, gz_t in ((info, 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
                           (depth, 'sensor_msgs/msg/Image', 'gz.msgs.Image')):
        assert e.get('ros_type_name') == ros_t, '%s 的 ros_type_name 应为 %s' % (ros_t, ros_t)
        assert e.get('gz_type_name') == gz_t, '%s 的 gz_type_name 应为 %s' % (ros_t, gz_t)
        assert e.get('direction') == 'GZ_TO_ROS', '%s 的 direction 应为 GZ_TO_ROS' % ros_t
        assert e.get('qos_profile') == 'SENSOR_DATA', (
            '%s 的 qos_profile 必须 SENSOR_DATA（best-effort）；reliable 会积压引入秒级延迟'
            % ros_t)


def test_bridge_labels_are_evaluation_only():
    runtime = ROOT / 'src/agc_perception'
    for path in (runtime / 'src').glob('*.cpp'):
        assert '/seg/labels_map' not in _strip_comments(_read(path)), path
    assert '/seg/labels_map' not in _read(runtime / 'config/perception.yaml')


def test_own_px4_injects_sys_autostart_4001():
    from agc_sim.px4_runtime import own_model_environment

    for path in (W6_LAUNCH, AIR_LAUNCH):
        assert 'own_model_environment(' in _read(path)
    for model in (SIM_MODEL, 'gz_agc_x500'):
        env = own_model_environment(model, '/px4/resources', '/agc_sim/share')
        assert env['PX4_SYS_AUTOSTART'] == '4001'
        assert '/agc_sim/share/models' in env['GZ_SIM_RESOURCE_PATH'].split(':')
    assert own_model_environment('gz_x500', '/px4/resources', '/agc_sim/share') == {
        'GZ_SIM_RESOURCE_PATH': '/px4/resources',
    }


def test_no_new_airframe_in_toolchain():
    if not PX4_AIRFRAMES.is_dir():
        import pytest
        pytest.skip('本机无 PX4 airframes 目录（toolchain 未检出）')
    names = sorted(p.name for p in PX4_AIRFRAMES.iterdir() if p.is_file())
    bad = [n for n in names if 'agc' in n.lower() or 'nadir' in n.lower()]
    assert not bad, (
        'toolchain/PX4-Autopilot 是 pin 的外部依赖，**禁止**在其中新增 airframe：%r。'
        '机型解析应走 PX4_SYS_AUTOSTART（本文件第 5 组断言），不得改工具链' % bad)


def test_no_vision_consumer_of_nadir_image():
    """RGB 原图不得被任何节点订阅（仍仅取证/测绘、不接任务链）。

  注意区分：**RGB 原图**无消费者；**分割标签**（`/agc/air/nadir/seg/labels_map`）
  仅供离线评价，两者是不同的桥条目。

 **判据是"有没有订阅者"，不是"代码里有没有出现 nadir 字样"**：
 机型选择（`nadir_sim_model` / `own_repo_model`）必然出现该词，那不是消费者。
 第一版按"出现即违规"判，把 launch 里的机型开关全判成消费者——过宽的闸门会被人关掉，
 等于没有闸门。故改为查**订阅/回调**形态：
 * C++/Python 里对 `ROS_IMAGE_TOPIC` 字面量的订阅调用；
 * 任何 `create_subscription` / `image_transport` / `rclcpp::Subscription` 附近的该话题；
 * yaml 里把它当 `ros_topic_name` 之外的输入（桥自身条目已排除）。
    """
    topic = ROS_IMAGE_TOPIC
    src_root = ROOT / 'src'
    if not src_root.is_dir():
        import pytest
        pytest.skip('无 src 目录')
    offenders = []
    pats = [
        re.compile(r'create_subscription\s*\([^)]*' + re.escape(topic)),
        re.compile(re.escape(topic) + r'[^\n]{0,80}(subscribe|Subscription|create_subscription)'),
        re.compile(r'image_transport[^\n]{0,120}' + re.escape(topic)),
    ]
    for f in list(src_root.rglob('*.py')) + list(src_root.rglob('*.cpp')) + \
            list(src_root.rglob('*.hpp')):
        try:
            txt = f.read_text(encoding='utf-8', errors='ignore')
        except OSError:
            continue
        if topic not in txt:
            continue
        code = '\n'.join(ln for ln in txt.splitlines() if not ln.lstrip().startswith(('#', '//')))
        for pat in pats:
            if pat.search(code):
                offenders.append(str(f.relative_to(ROOT)))
                break
    assert not offenders, (
        '发现 %s 的订阅者（本相机应无消费者，识别仍靠真值 gt_adapter）：\n  %s'
        % (topic, '\n  '.join(offenders)))


def _strip_code_comments(txt: str, suffix: str) -> str:
    """去注释但保留行结构（便于按行定位），用于"发布者"类结构判定。"""
    if suffix in ('.py',):
        return '\n'.join(re.sub(r'#.*$', '', ln) for ln in txt.splitlines())
    out = []
    for ln in txt.splitlines():
        out.append(re.sub(r'//.*$', '', ln))
    # 块注释 /* ... */
    return re.sub(r'/\*.*?\*/', '', '\n'.join(out), flags=re.S)


def _call_args(code: str, fname: str) -> list[tuple[int, int, list[str]]]:
    """抽出所有 `fname(...)` 调用：(起始位置, 结束位置, **顶层实参**列表)。

 正确处理嵌套括号 / C++ 模板尖括号 / 字符串字面量 —— 不能像第一版那样用 `[^;]{0,N}`
 跨行瞎扫，那会把**相邻的另一次调用**吞进来（实测把 `create_subscription` 的实参
 当成 `create_publisher` 的实参，误判出假的发布者）。
    """
    calls = []
    for m in re.finditer(r'\b' + re.escape(fname) + r'\b', code):
        i = m.end()
        # 跳过模板实参 <...>（C++）
        while i < len(code) and code[i] in ' \t\n':
            i += 1
        if i < len(code) and code[i] == '<':
            depth = 0
            while i < len(code):
                if code[i] == '<':
                    depth += 1
                elif code[i] == '>':
                    depth -= 1
                    if depth == 0:
                        i += 1
                        break
                i += 1
        while i < len(code) and code[i] in ' \t\n':
            i += 1
        if i >= len(code) or code[i] != '(':
            continue
        # 平衡括号取整段实参
        depth, j, in_str = 0, i, None
        while j < len(code):
            c = code[j]
            if in_str:
                if c == in_str and code[j - 1] != '\\':
                    in_str = None
            elif c in '\'"':
                in_str = c
            elif c == '(':
                depth += 1
            elif c == ')':
                depth -= 1
                if depth == 0:
                    break
            j += 1
        inner = code[i + 1:j]
        # 顶层逗号切分
        args, depth2, buf, in_str = [], 0, [], None
        for c in inner:
            if in_str:
                buf.append(c)
                if c == in_str:
                    in_str = None
                continue
            if c in '\'"':
                in_str = c
                buf.append(c)
            elif c in '(<[':
                depth2 += 1
                buf.append(c)
            elif c in ')>]':
                depth2 -= 1
                buf.append(c)
            elif c == ',' and depth2 == 0:
                args.append(''.join(buf).strip())
                buf = []
            else:
                buf.append(c)
        if buf:
            args.append(''.join(buf).strip())
        calls.append((m.start(), j, args))
    return calls


def _topic_defaults(code: str) -> dict[str, str]:
    """`变量 -> /agc/targets`：该变量**在它自己那次 declare_parameter 调用里**取了 /agc/targets。

 **为什么不能用 `[^;]*?` 正则**：那会跨行把**下一条** declare_parameter 的默认值
 （如 `targets_topic`）算到上一行的变量（如 `goal_topic`）头上。实测因此把
 `agc_rl/high_level_node.py` 的 `self.goal_topic` 误认成 /agc/targets 的发布话题。
 ⇒ 必须按**单次调用的实参**判定。
    """
    out = {}
    for start, _end, args in _call_args(code, 'declare_parameter'):
        if not any('/agc/targets' in a for a in args):
            continue
        head = code[max(0, start - 200):start]
        m = re.search(r'([A-Za-z_][A-Za-z0-9_]*)\s*=\s*(?:self\.)?\s*$', head)
        if m:
            out[m.group(1)] = '/agc/targets'
    return out


def test_targets_publisher_is_still_gt_adapter_only():
    """/agc/targets 的发布者仍是 gt_adapter —— 相机不得改变任务链的数据来源。

 **这条判据写错过两次，记下来防止再犯**（两次都是"判据与真实代码脱节"）：

 1. 第一版在 `create_publisher` 的**同一行**里 grep `/agc/targets`。但该话题在代码里是
 **参数默认值**（`target_topic_`），`create_publisher` 收到的是**变量**，故永远匹配不到
 ⇒ 断言恒空。这比没有断言更糟：它会让"真的多了一个发布者"也照样绿。
 2. 第二版改成"`create_publisher` 附近 200 字符内出现该变量"。但 `[^;]` 会跨行吞掉**下一条**
       `create_subscription(..., self.targets_topic, ...)`，把 `agc_rl/high_level_node.py`
 （它只**订阅** targets、发布的是 goal_topic）误判成发布者。

    **正确做法**：解析 `create_publisher(...)` 的**顶层实参**，只看**话题那个实参**：
 * C++ `create_publisher<Msg>(topic, qos)` → 实参[0] 是话题；
      * Python `self.create_publisher(Msg, topic, qos)` → 实参[1] 是话题。
 再把该实参解析成"字面量 / 已知默认值为 /agc/targets 的变量"，只有后者才算发布者。
 另加**退化保护**：一处发布者都找不到即 FAIL（说明判据已与代码脱节）。
    """
    src_root = ROOT / 'src'
    if not src_root.is_dir():
        import pytest
        pytest.skip('无 src 目录')

    publishers = []   # (file, topic_expr)
    candidates = []   # 把 /agc/targets 作默认值的文件（订阅方也会在此）
    for f in list(src_root.rglob('*.cpp')) + list(src_root.rglob('*.py')):
        try:
            txt = f.read_text(encoding='utf-8', errors='ignore')
        except OSError:
            continue
        if '/agc/targets' not in txt:
            continue
        code = _strip_code_comments(txt, f.suffix)
        defaults = _topic_defaults(code)
        if defaults:
            candidates.append(str(f.relative_to(ROOT)))
        for _s, _e, args in _call_args(code, 'create_publisher'):
            # 话题实参位置：Python 是第 2 个，C++ 是第 1 个
            idx = 1 if f.suffix == '.py' else 0
            if len(args) <= idx:
                continue
            topic_expr = args[idx]
            if '/agc/targets' in topic_expr:
                publishers.append((str(f.relative_to(ROOT)), topic_expr))
                continue
            ident = re.fullmatch(r'(?:self\.)?([A-Za-z_][A-Za-z0-9_]*)', topic_expr.strip())
            if ident and ident.group(1) in defaults:
                publishers.append((str(f.relative_to(ROOT)), topic_expr))

    assert publishers, (
        '没解析出 /agc/targets 的任何发布者 —— 判据已与代码脱节（例如发布方式又变了）。'
        '把 /agc/targets 作默认值的候选文件：%r。'
        '**不得**让它退化成空断言（那会让新增发布者也照样绿）' % (candidates,))
    non_gt = [p for p, _ in publishers if 'gt_adapter' not in p]
    assert not non_gt, (
        '/agc/targets 的发布者必须只有 gt_adapter（识别仍靠真值，ADR-0009 (a2)），另发现：%r。'
        '全部发布点：%r' % (non_gt, publishers))


# --------------------------------------------------------------------------------------
# 6. 感知地图链：分割传感器 / 桥条目 / 障碍标签（立项后新增的正向守护）
# --------------------------------------------------------------------------------------
@pytest.mark.parametrize('resolution', ['768', '512'])
def test_opt_in_segmentation_matches_depth_intrinsics(resolution):
    root = ElementTree.fromstring(_nadir_sdf(
        enable_nadir_seg='true', nadir_resolution=resolution,
        nadir_update_rate_hz='5.5', visualize_nadir='false'))
    depth, seg = root.findall(".//link[@name='nadir_cam_link']/sensor")
    assert seg.get('type') == 'segmentation'
    assert seg.findtext('always_on') == '0'
    assert seg.findtext('visualize') == depth.findtext('visualize') == 'false'
    assert seg.findtext('camera/segmentation_type') == 'semantic'
    assert seg.findtext('topic') == GZ_SEG_TOPIC
    assert seg.findtext('camera/camera_info_topic') == ROS_SEG_INFO_TOPIC
    for path in ('pose', 'camera/horizontal_fov', 'camera/clip/near', 'camera/clip/far'):
        assert seg.findtext(path) == depth.findtext(path)
    for sensor in (depth, seg):
        assert sensor.findtext('camera/image/width') == resolution
        assert sensor.findtext('camera/image/height') == resolution
        assert sensor.findtext('update_rate') == '5.5'


def test_segmentation_labels_bridge_entry():
    """labels_map + 分割 camera_info 桥条目存在且类型 / 方向 / QoS 正确。"""
    entries = _bridge_entries()
    for topic, ros_type, gz_type in (
        (ROS_SEG_LABELS_TOPIC, 'sensor_msgs/msg/Image', 'gz.msgs.Image'),
        (ROS_SEG_INFO_TOPIC, 'sensor_msgs/msg/CameraInfo', 'gz.msgs.CameraInfo'),
    ):
        key = (topic, topic)
        assert key in entries, 'bridge.yaml 缺少 %s 条目' % topic
        e = entries[key]
        assert e.get('ros_type_name') == ros_type, '%s 的 ros_type_name' % topic
        assert e.get('gz_type_name') == gz_type, '%s 的 gz_type_name' % topic
        assert e.get('direction') == 'GZ_TO_ROS'
        assert e.get('qos_profile') == 'SENSOR_DATA'
        assert e.get('lazy') is True


def test_obstacles_carry_segmentation_label():
    """世界生成链给每个障碍 model 打 gz-sim-label-system 标签（地面/背景不显影）。"""
    src = _read(ROOT / 'src' / 'agc_sim' / 'launch' / 'world_bringup.launch.py')
    assert 'gz-sim-label-system' in src, '障碍 SDF 注入链缺少 label 插件'
    assert 'OBSTACLE_SEG_LABEL' in src and '_label_plugin_sdf' in src, (
        'label 应以单一常量 + 单一辅助函数注入，避免两处重复定义')
    assert 'gz::sim::systems::Label' in src


def test_self_occlusion_label_is_offline_only():
    """自车标签保留给离线真值，不参与在线分割。"""
    car = ROOT / 'src/agc_sim/models/agc_car/agc_car.sdf.xacro'
    projection = ROOT / 'src/agc_perception/src/nadir_projection.cpp'
    car_label = re.search(
        r'<plugin\b[^>]*filename="gz-sim-label-system"[^>]*>\s*<label>(\d+)</label>',
        _strip_comments(_read(car)),
    )
    assert car_label and car_label.group(1) == '11'
    assert 'kSelfOcclusionLabel' not in _read(projection)
