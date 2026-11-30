"""Shared render settings for composition and standalone Gazebo bringup."""

import math
import shlex
from pathlib import Path
from xml.etree import ElementTree


NADIR_SIM_MODEL = 'gz_agc_x500_nadir'
NADIR_MODEL = 'agc_x500_nadir'

# The build-time xacro defaults provide the same baseline asset outside launch.
_DEFAULT_NADIR_RESOLUTION = '768'
_CAMERA_ARGUMENTS = (
    ('nadir_camera_type', 'depth', ('depth', 'rgbd'), '下视深度传感器类型；rgbd 为对照档'),
    ('nadir_resolution', _DEFAULT_NADIR_RESOLUTION, ('768', '1152', '512'),
     '下视正方形分辨率；512 需车载 3D LiDAR'),
    ('nadir_update_rate_hz', '6', None, '下视传感器帧率（仿真秒，有限正数）'),
    ('enable_nadir_seg', 'false', ('true', 'false'), '仅离线取证：添加惰性下视语义分割相机'),
)
_SHADOW_ARGUMENT = ('enable_shadows', 'auto', ('auto', 'true', 'false'),
                    '渲染阴影（auto：Gazebo -s 无头关闭，有 GUI 保留）')
_RENDER_ARGUMENTS = (*_CAMERA_ARGUMENTS, _SHADOW_ARGUMENT)
RENDER_ARGUMENT_NAMES = tuple(name for name, *_ in _RENDER_ARGUMENTS)
# A matched evaluation pair must not add an RViz/marker workload only to the GUI arm.
_EVALUATION = dict(backend='full', step_mode='realtime', enable_shadows='true', viz=False)
EVALUATION_PRESETS = ('accept_gui', 'eval_headless')
FIDELITY_PRESETS = (*EVALUATION_PRESETS, 'train_headless')
COMPAT_FIDELITY_PRESET = 'minimal_ground'
_PRESETS = {
    'accept_gui': dict(_EVALUATION, headless=False),
    'eval_headless': dict(_EVALUATION, headless=True),
    'train_headless': dict(backend='full', headless=True, viz=False, step_mode='lockstep_sync',
                           enable_shadows='false'),
    COMPAT_FIDELITY_PRESET: dict(backend='lightweight', headless=True, viz=False, car_enable_lidar=False,
                                 enable_shadows='false'),
}
INHERIT_FIDELITY = 'inherit'


def gz_server_only(gz_args):
    tokens = shlex.split(gz_args)
    return '-s' in tokens or '--server-only' in tokens


def fidelity_bool(name, value):
    if isinstance(value, bool):
        return value
    if value in ('true', 'false'):
        return value == 'true'
    raise ValueError(f'{name} 必须为 true 或 false')


def resolve_fidelity_preset(preset=None, *, backend=None, headless=None, viz=None, step_mode=None,
                            car_enable_lidar=None, px4_sim_model=None, gz_args=None,
                            entities='all', default_backend='lightweight', **render_overrides):
    """Resolve caller overrides first, then validate the effective topology and render profile."""
    from .step_mode import STEP_MODES

    if preset == 'fast_coop':
        raise ValueError('fast_coop 未开放：现有 kinematic_uav 仅接入 lightweight 只读观察编队')
    if preset is not None and preset not in _PRESETS:
        raise ValueError(f'未知 fidelity_preset={preset!r}（可用：{" | ".join(FIDELITY_PRESETS)}；'
                         f'兼容：{COMPAT_FIDELITY_PRESET}）')
    if entities not in ('all', 'air', 'target'):
        raise ValueError(f'未知实体组合：{entities!r}')
    defaults = dict(backend=default_backend, headless=False, viz=False, step_mode='realtime',
                    car_enable_lidar=True, px4_sim_model=NADIR_SIM_MODEL,
                    **{name: default for name, default, _, _ in _RENDER_ARGUMENTS})
    defaults.update(_PRESETS.get(preset, {}))
    overrides = dict(backend=backend, headless=headless, viz=viz, step_mode=step_mode,
                     car_enable_lidar=car_enable_lidar, px4_sim_model=px4_sim_model,
                     **render_overrides)
    unknown = overrides.keys() - defaults.keys()
    if unknown:
        raise ValueError(f'未知保真参数：{", ".join(sorted(unknown))}')

    def effective(values, selected_gz_args=None):
        selected_backend = values['backend']
        if selected_backend not in ('full', 'lightweight'):
            raise ValueError(f'未知 backend={selected_backend!r}（可用：full | lightweight）')
        if entities != 'all' and selected_backend != 'full':
            raise ValueError('实体子集验证需要 full 后端')
        if values['step_mode'] not in STEP_MODES:
            raise ValueError(f'未知 step_mode={values["step_mode"]!r}（可用：{" | ".join(STEP_MODES)}）')
        model = values['px4_sim_model']
        if not isinstance(model, str) or not model.strip():
            raise ValueError('px4_sim_model 不得为空')
        own = selected_backend == 'full' and entities != 'target'
        lidar = fidelity_bool('car_enable_lidar', values['car_enable_lidar']) and entities == 'all'
        is_headless = fidelity_bool('headless', values['headless'])
        explicit_gz_args = selected_gz_args is not None
        if not explicit_gz_args:
            selected_gz_args = '-s' if is_headless else ''
        else:
            if not selected_gz_args.strip() or any(flag in shlex.split(selected_gz_args)
                                                   for flag in ('-g', '--gui-only')):
                raise ValueError('gz_args 必须启动仿真服务端（不能只启动 GUI）')
            is_headless = gz_server_only(selected_gz_args)
            if headless is not None and is_headless != fidelity_bool('headless', headless):
                raise ValueError('headless 与显式 gz_args 不一致')
        render = fidelity_profile(
            selected_gz_args, has_nadir=own and model == NADIR_SIM_MODEL, has_car_lidar=lidar,
            **{name: values[name] for name in RENDER_ARGUMENT_NAMES})
        if (preset in (*EVALUATION_PRESETS, 'train_headless') and is_headless
                and render['nadir_active'] and explicit_gz_args
                and '--headless-rendering' not in shlex.split(selected_gz_args)):
            raise ValueError(f'{preset} 的无头下视渲染需要 --headless-rendering')
        return dict(backend=selected_backend, headless=is_headless,
                    viz=not is_headless if values['viz'] is None else fidelity_bool('viz', values['viz']),
                    step_mode=values['step_mode'], car_enable_lidar=lidar,
                    px4_sim_model=model if own else '', **render)

    selected = effective({**defaults, **{k: v for k, v in overrides.items() if v is not None}}, gz_args)
    tier = 'unclassified' if preset is None else 'non_acceptance'
    if preset in FIDELITY_PRESETS and entities == 'all' and selected == effective(defaults):
        tier = 'headless_stats_unverified' if selected['headless'] else 'acceptance_candidate'
    # Configuration only: even the unchanged GUI baseline does not establish formal acceptance.
    return dict(fidelity_preset=preset or 'legacy', acceptance_tier=tier, **selected)


def fidelity_launch_arguments(*, camera=True, inherit=False):
    from launch.actions import DeclareLaunchArgument

    args = _RENDER_ARGUMENTS if camera else (_SHADOW_ARGUMENT,)
    return [DeclareLaunchArgument(name, default_value=INHERIT_FIDELITY if inherit else default,
                                  choices=([INHERIT_FIDELITY] if inherit else []) + list(choices) if choices else None,
                                  description=desc)
            for name, default, choices, desc in args]


def fidelity_profile(gz_args, *, has_nadir, has_car_lidar, nadir_camera_type='depth',
                     nadir_resolution=_DEFAULT_NADIR_RESOLUTION, nadir_update_rate_hz='6',
                     enable_nadir_seg='false', enable_shadows='auto'):
    """Resolve and validate the inputs before any generated assets or processes are needed."""
    if nadir_camera_type not in ('depth', 'rgbd'):
        raise ValueError('nadir_camera_type 必须为 depth 或 rgbd')
    if nadir_resolution not in ('1152', '768', '512'):
        raise ValueError('nadir_resolution 必须为 1152、768 或 512')
    if nadir_resolution == '512' and not (has_nadir and has_car_lidar):
        raise ValueError('nadir_resolution=512 需要下视机型及启用车载 3D LiDAR 的地面车')
    try:
        rate = float(nadir_update_rate_hz)
    except (TypeError, ValueError) as error:
        raise ValueError('nadir_update_rate_hz 必须为有限正数') from error
    if not math.isfinite(rate) or rate <= 0:
        raise ValueError('nadir_update_rate_hz 必须为有限正数')
    if enable_nadir_seg not in ('true', 'false'):
        raise ValueError('enable_nadir_seg 必须为 true 或 false')
    if enable_shadows not in ('auto', 'true', 'false'):
        raise ValueError('enable_shadows 必须为 auto、true 或 false')
    if not has_nadir and (nadir_camera_type != 'depth' or nadir_resolution != _DEFAULT_NADIR_RESOLUTION or
                          rate != 6 or enable_nadir_seg != 'false'):
        raise ValueError('下视渲染档位需要启动 gz_agc_x500_nadir 己方机型')
    server_only = gz_server_only(gz_args)
    return {
        'nadir_active': has_nadir,
        'nadir_camera_type': nadir_camera_type,
        'nadir_resolution': int(nadir_resolution),
        'nadir_update_rate_hz': rate,
        'enable_nadir_seg': enable_nadir_seg == 'true',
        'enable_shadows': not server_only if enable_shadows == 'auto' else enable_shadows == 'true',
        'visualize_nadir': has_nadir and not server_only,
    }


def fidelity_launch_values(context, *, camera=True, inherit=False):
    from launch.substitutions import LaunchConfiguration

    args = _RENDER_ARGUMENTS if camera else (_SHADOW_ARGUMENT,)
    values = {name: LaunchConfiguration(name, default=INHERIT_FIDELITY if inherit else default).perform(context)
              for name, default, _, _ in args}
    return {name: value for name, value in values.items() if not inherit or value != INHERIT_FIDELITY}


def fidelity_world_arguments(profile, *, camera=True):
    args = (*_CAMERA_ARGUMENTS, _SHADOW_ARGUMENT) if camera else (_SHADOW_ARGUMENT,)
    return {name: str(profile[name]).lower() for name, _, _, _ in args}


def patch_world_shadows(sdf_text):
    """Disable both shadow controls; leave the world collision/physics content alone."""
    root = ElementTree.fromstring(sdf_text, parser=ElementTree.XMLParser(
        target=ElementTree.TreeBuilder(insert_comments=True)))
    cast_shadows = root.find("./world/light[@name='sun']/cast_shadows")
    scene_shadows = root.find('./world/scene/shadows')
    if cast_shadows is None or scene_shadows is None:
        raise RuntimeError('world SDF 缺少太阳或场景阴影控制节点')
    cast_shadows.text = scene_shadows.text = 'false'
    return ElementTree.tostring(root, encoding='unicode')


def write_nadir_model(sim_share, resource_root, profile):
    """Stage only this model; PX4 requests `<model>/model.sdf` from the Gazebo server."""
    import xacro

    model = Path(resource_root) / NADIR_MODEL
    model.mkdir(parents=True, exist_ok=False)
    source = Path(sim_share) / 'models' / NADIR_MODEL
    mappings = fidelity_world_arguments(profile)
    del mappings['enable_shadows']
    mappings['visualize_nadir'] = str(profile['visualize_nadir']).lower()
    sdf = xacro.process_file(str(source / 'model.sdf.xacro'), mappings=mappings)
    (model / 'model.sdf').write_text(sdf.toxml(), encoding='utf-8')
    (model / 'model.config').write_bytes((source / 'model.config').read_bytes())
    return model / 'model.sdf'
