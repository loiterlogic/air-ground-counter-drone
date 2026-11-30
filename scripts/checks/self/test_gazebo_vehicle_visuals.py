"""Gazebo 车与目标机的显示和物理模型回归。"""

import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import pytest
from env_capabilities import require_git_history, require_toolchain  # noqa: E402

ROOT = Path(__file__).resolve().parents[3]
MODELS = Path('src/agc_sim/models')
CAR = MODELS / 'agc_car/agc_car.sdf.xacro'
TARGET = MODELS / 'target_uav/target_uav.sdf.xacro'
BASELINE = '84894ce'
PX4_MODELS = ROOT / 'toolchain/PX4-Autopilot/Tools/simulation/gz/models'
XACRO = shutil.which('xacro') or '/opt/ros/jazzy/bin/xacro'


def expand(path, *args):
    if not Path(XACRO).is_file():
        pytest.skip('需要 ROS Jazzy 的 xacro')
    data = subprocess.check_output([XACRO, path, *args], text=True)
    return ET.fromstring(data).find('model')


def baseline(path, tmp_path, *args):
    source = tmp_path / path.name
    source.write_bytes(subprocess.check_output(
        ['git', 'show', f'{BASELINE}:{path}'], cwd=ROOT))
    return expand(source, *args)


def without_highlight(model, link_name):
    link = model.find(f"link[@name='{link_name}']")
    link.remove(link.find('visual'))
    return model


def canonical(model):
    return ET.canonicalize(ET.tostring(model), strip_text=True)


def test_car_has_visible_roof_mesh_and_preserves_physics(tmp_path):
    require_toolchain("toolchain/PX4-Autopilot/Tools/simulation/gz/models")
    current = expand(ROOT / CAR)
    original = without_highlight(baseline(CAR, tmp_path), 'car/highlight')
    roof = "link[@name='car/base_link']/visual[@name='top_plate_visual']"
    assert current.findtext(roof + '/geometry/mesh/uri') == 'model://agc_car/meshes/top_plate.stl'
    assert (ROOT / MODELS / 'agc_car/meshes/top_plate.stl').is_file()
    assert current.find(roof + '/material/emissive') is not None
    lidar = current.find("link[@name='car/lidar_link']/sensor[@name='lidar3d']/lidar")
    noise = lidar.find('noise')
    assert noise is not None and noise.findtext('type') == 'gaussian'
    assert float(noise.findtext('mean')) == 0.0
    assert float(noise.findtext('stddev')) == pytest.approx(0.015)
    lidar.remove(noise)
    # 雷达安装高度和垂直扫描由下方近场覆盖用例核对。
    for model in (original, current):
        link = model.find("link[@name='car/lidar_link']")
        pose = link.find('pose')
        xyz_rpy = pose.text.split()
        xyz_rpy[2] = '0'
        pose.text = ' '.join(f'{float(value):g}' for value in xyz_rpy)
        scan = link.find("sensor[@name='lidar3d']/lidar/scan")
        scan.remove(scan.find('vertical'))
        visual = model.find(roof)
        visual.remove(visual.find('material'))
    assert canonical(current) == canonical(original)


def test_target_keeps_px4_model_without_highlight(tmp_path):
    require_git_history()
    current = expand(ROOT / TARGET, 'controlled:=true')
    original = without_highlight(baseline(TARGET, tmp_path, 'controlled:=true'),
                                 'target_highlight')
    assert current.findtext('include/uri') == 'model://x500'
    assert canonical(current) == canonical(original)
    assert canonical(expand(ROOT / TARGET)) == canonical(baseline(TARGET, tmp_path))


def test_controlled_target_resolves_px4_model(tmp_path):
    gz = shutil.which('gz')
    if gz is None or not PX4_MODELS.is_dir():
        pytest.skip('需要 Gazebo CLI 和本机 PX4 模型库')
    model = expand(ROOT / TARGET, 'controlled:=true')
    sdf = ET.Element('sdf', version='1.8')
    sdf.append(model)
    file = tmp_path / 'target.sdf'
    ET.ElementTree(sdf).write(file)
    result = subprocess.run(
        [gz, 'sdf', '-p', file], check=True, capture_output=True, text=True,
        env=dict(os.environ, SDF_PATH=str(PX4_MODELS), GZ_SIM_RESOURCE_PATH=str(PX4_MODELS)),
    )
    parsed = ET.fromstring(result.stdout).find('model')
    assert parsed.attrib['name'] == 'target_uav'
    assert parsed.find("link[@name='base_link']/visual") is not None
    assert parsed.find("link[@name='target_highlight']/visual") is None


def test_dual_source_mount_and_height_are_derived_from_calibration():
    car = expand(ROOT / CAR)
    mount = car.findtext("link[@name='car/lidar_link']/pose").split()
    assert len(mount) == 6 and all(float(mount[i]) == 0.0 for i in (0, 1, 3, 4, 5))
    assert float(mount[2]) == pytest.approx(0.57)
    vertical = car.find("link[@name='car/lidar_link']/sensor[@name='lidar3d']/lidar/scan/vertical")
    low = float(vertical.findtext('min_angle'))
    high = float(vertical.findtext('max_angle'))
    samples = int(vertical.findtext('samples'))
    assert low == pytest.approx(-0.750491578)
    assert high == pytest.approx(-low)
    assert samples == 44
    assert (high - low) / (samples - 1) == pytest.approx(0.034906585)
    for pkg in ('agc_ground', 'agc_perception'):
        launch = ROOT / 'src' / pkg / 'launch' / (pkg.removeprefix('agc_') + '_bringup.launch.py')
        text = launch.read_text()
        assert "'config/sensor_extrinsics.yaml'" in text
        assert "'lidar_max_points': max_points" in text
        assert "'lidar_h_top_m': roof_height" in text
        assert "car['perception']['min_obstacle_height_m']" in text
        assert 'parameters=common + [lidar_params,' in text
